#include "publisher.h"

#include <math.h>

#include <kj/io.h>

#include "common/timing.h"

namespace podlinkd {
namespace {

cereal::PodSide side_enum(uint8_t s) { return s == 1 ? cereal::PodSide::LEFT : s == 2 ? cereal::PodSide::RIGHT : cereal::PodSide::UNASSIGNED; }
cereal::PodSyncState sync_enum(uint8_t s) {
    switch (s) {
        case 1: return cereal::PodSyncState::LOCKED;
        case 2: return cereal::PodSyncState::HOLDOVER;
        case 3: return cereal::PodSyncState::LOST;
        default: return cereal::PodSyncState::INIT;
    }
}
inline uint64_t u64(int64_t v) { return v > 0 ? static_cast<uint64_t>(v) : 0; }
inline int64_t now_ns() { return static_cast<int64_t>(nanos_since_boot()); }

// LSM6DSV16X sensitivities (data sheet), by the FS codes of the config: counts -> rad/s and m/s^2
const double kGyroDpsPerLsb[5] = {0.004375, 0.00875, 0.0175, 0.035, 0.070};
const double kAccelMgPerLsb[4] = {0.061, 0.122, 0.244, 0.488};
constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;

}  // namespace

Publisher::Publisher()
    : pm_(new PubMaster({"podLinkState", "podFrame", "podDetections", "podLanes", "podImu", "podEncodeIdx"})) {}
Publisher::~Publisher() = default;

template <class Build, class Stamp>
int64_t Publisher::emit(Scratch& s, const char* name, bool valid, Build&& build, Stamp&& stamp) {
    capnp::MallocMessageBuilder mb(kj::arrayPtr(s.words.data(), s.words.size()));
    auto evt = mb.initRoot<cereal::Event>();
    build(evt);
    const int64_t t = now_ns();   // t_pub: the last statement before the message is serialised and sent
    stamp(evt, static_cast<uint64_t>(t));
    evt.setLogMonoTime(static_cast<uint64_t>(t));
    evt.setValid(valid);
    const size_t words = capnp::computeSerializedSizeInWords(mb);
    pl::MutexLock lk(mu_);
    if (words <= s.out.size()) {
        kj::ArrayOutputStream os(kj::arrayPtr(reinterpret_cast<capnp::byte*>(s.out.data()), s.out.size() * sizeof(capnp::word)));
        capnp::writeMessage(os, mb);
        pm_->send(name, reinterpret_cast<capnp::byte*>(s.out.data()), os.getArray().size());
    } else {   // larger than the scratch: heap fallback
        kj::Array<capnp::word> flat = capnp::messageToFlatArray(mb);
        pm_->send(name, reinterpret_cast<capnp::byte*>(flat.begin()), flat.size() * sizeof(capnp::word));
    }
    return t;
}

int64_t Publisher::frame(Scratch& s, int slot, uint8_t side, const pl_frame_meta& fm, uint32_t seq, uint64_t tx_pod, int64_t rx,
                         const Times& tm, int64_t mid_pod) {
    // every stamp of the message converts with a valid bound, or none does (Times::convert_all); boot[0..3] = sof, isp, tx, [mid]
    size_t ns = 0;
    s.pod[ns++] = static_cast<int64_t>(fm.t_sof_ns); s.pod[ns++] = static_cast<int64_t>(fm.t_isp_ns); s.pod[ns++] = static_cast<int64_t>(tx_pod);
    if (mid_pod) s.pod[ns++] = mid_pod;
    const bool conv = tm.convert_all(s.pod.data(), ns, s.boot.data());
    return emit(s, "podFrame", conv,
        [&](cereal::Event::Builder& e) {
            auto m = e.initPodFrame();
            m.setVersion(1);
            m.setPod(static_cast<uint8_t>(slot));
            m.setSide(side_enum(side));
            m.setCam(fm.cam);
            m.setFrameId(fm.frame_id);
            m.setFlags(fm.flags);
            m.setSeq(seq);
            m.setSofPodNs(fm.t_sof_ns);
            m.setIspPodNs(fm.t_isp_ns);
            m.setTxPodNs(tx_pod);
            m.setTimesConverted(conv);
            if (conv) {
                m.setSofNs(u64(s.boot[0]));
                m.setIspNs(u64(s.boot[1]));
                m.setTxNs(u64(s.boot[2]));
                if (mid_pod) m.setMidExposureNs(u64(s.boot[3]));
            }
            m.setMidExposureValid(conv && mid_pod != 0);
            m.setRxNs(tm.rx_boot_ns());
            m.setExposureUs(fm.exposure_us);
            m.setGain(static_cast<float>(fm.gain_q8) / 256.0f);
            m.setWidth(fm.width);
            m.setHeight(fm.height);
            m.setSyncState(sync_enum(tm.state()));
            m.setSyncBoundNs(conv ? tm.bound() : UINT64_MAX);
            m.setStampBoundNs(static_cast<uint64_t>(std::max<int64_t>(0, tm.stamp_bound_ns)));
            m.setTimeFlags(tm.flags);
        },
        [&](cereal::Event::Builder& e, uint64_t t) { e.getPodFrame().setPubNs(t); });
}

int64_t Publisher::detections(Scratch& s, int slot, uint8_t side, const pl::ListView& v, uint32_t seq, uint64_t tx_pod, int64_t rx,
                              const Times& tm, int64_t mid_pod, bool mid_valid) {
    size_t ns = 0;   // sof, done, tx, [mid]
    s.pod[ns++] = static_cast<int64_t>(v.h.t_sof_ns); s.pod[ns++] = static_cast<int64_t>(v.h.t_done_ns); s.pod[ns++] = static_cast<int64_t>(tx_pod);
    if (mid_valid) s.pod[ns++] = mid_pod;
    const bool conv = tm.convert_all(s.pod.data(), ns, s.boot.data());
    return emit(s, "podDetections", conv,
        [&](cereal::Event::Builder& e) {
            auto m = e.initPodDetections();
            m.setVersion(1);
            m.setPod(static_cast<uint8_t>(slot));
            m.setSide(side_enum(side));
            m.setCam(v.h.cam);
            m.setFrameId(v.h.frame_id);
            m.setModelId(v.h.model_id);
            m.setFlags(v.h.flags);
            m.setSeq(seq);
            m.setSofPodNs(v.h.t_sof_ns);
            m.setDonePodNs(v.h.t_done_ns);
            m.setTxPodNs(tx_pod);
            m.setTimesConverted(conv);
            m.setMidExposureValid(conv && mid_valid);
            if (conv) {
                m.setSofNs(u64(s.boot[0]));
                if (mid_valid) m.setMidExposureNs(u64(s.boot[3]));
                m.setDoneNs(u64(s.boot[1]));
                m.setTxNs(u64(s.boot[2]));
            }
            m.setRxNs(tm.rx_boot_ns());
            m.setSyncState(sync_enum(tm.state()));
            m.setSyncBoundNs(conv ? tm.bound() : UINT64_MAX);
            m.setStampBoundNs(static_cast<uint64_t>(std::max<int64_t>(0, tm.stamp_bound_ns)));
            m.setTimeFlags(tm.flags);
            auto list = m.initDetections(v.h.count);
            for (unsigned i = 0; i < v.h.count; i++) {
                const pl_det d = pl::det_at(v, i);
                auto o = list[i];
                o.setScore(d.score);
                o.setCls(static_cast<cereal::PodDetections::Detection::Class>(d.cls));
                o.setFlags(d.flags);
                o.setAnchor(d.anchor);
                auto kx = o.initKpX(5);
                auto ky = o.initKpY(5);
                auto kv = o.initKpVisibility(5);
                for (unsigned k = 0; k < 5; k++) { kx.set(k, d.kp[k][0]); ky.set(k, d.kp[k][1]); kv.set(k, d.kp[k][2]); }
            }
        },
        [&](cereal::Event::Builder& e, uint64_t t) { e.getPodDetections().setPubNs(t); });
}

int64_t Publisher::lanes(Scratch& s, int slot, uint8_t side, const pl::ListView& v, uint32_t seq, uint64_t tx_pod, int64_t rx,
                         const Times& tm, int64_t mid_pod, bool mid_valid) {
    size_t ns = 0;   // sof, done, tx, [mid]
    s.pod[ns++] = static_cast<int64_t>(v.h.t_sof_ns); s.pod[ns++] = static_cast<int64_t>(v.h.t_done_ns); s.pod[ns++] = static_cast<int64_t>(tx_pod);
    if (mid_valid) s.pod[ns++] = mid_pod;
    const bool conv = tm.convert_all(s.pod.data(), ns, s.boot.data());
    return emit(s, "podLanes", conv,
        [&](cereal::Event::Builder& e) {
            auto m = e.initPodLanes();
            m.setVersion(1);
            m.setPod(static_cast<uint8_t>(slot));
            m.setSide(side_enum(side));
            m.setCam(v.h.cam);
            m.setFrameId(v.h.frame_id);
            m.setModelId(v.h.model_id);
            m.setFlags(v.h.flags);
            m.setSeq(seq);
            m.setSofPodNs(v.h.t_sof_ns);
            m.setDonePodNs(v.h.t_done_ns);
            m.setTxPodNs(tx_pod);
            m.setTimesConverted(conv);
            m.setMidExposureValid(conv && mid_valid);
            if (conv) {
                m.setSofNs(u64(s.boot[0]));
                if (mid_valid) m.setMidExposureNs(u64(s.boot[3]));
                m.setDoneNs(u64(s.boot[1]));
                m.setTxNs(u64(s.boot[2]));
            }
            m.setRxNs(tm.rx_boot_ns());
            m.setSyncState(sync_enum(tm.state()));
            m.setSyncBoundNs(conv ? tm.bound() : UINT64_MAX);
            m.setStampBoundNs(static_cast<uint64_t>(std::max<int64_t>(0, tm.stamp_bound_ns)));
            m.setTimeFlags(tm.flags);
            auto list = m.initLines(v.h.count);
            pl::LaneIter it(v);
            pl_lane_line l;
            const uint8_t* pts;
            unsigned i = 0;
            while (i < v.h.count && it.next(&l, &pts)) {
                auto o = list[i++];
                o.setKind(l.kind == PL_LANE_ROAD_EDGE ? cereal::PodLanes::Line::Kind::ROAD_EDGE : cereal::PodLanes::Line::Kind::LANE);
                o.setFlags(l.flags);
                o.setScore(l.score);
                auto xs = o.initXs(l.n_pts);
                auto ys = o.initYs(l.n_pts);
                for (unsigned k = 0; k < l.n_pts; k++) {
                    const pl_lane_pt pt = pl::lane_pt(pts, k);
                    xs.set(k, pt.x);
                    ys.set(k, pt.y);
                }
            }
        },
        [&](cereal::Event::Builder& e, uint64_t t) { e.getPodLanes().setPubNs(t); });
}

int64_t Publisher::imu(Scratch& s, int slot, uint8_t side, const pl::ImuView& v, uint32_t seq, uint64_t tx_pod, int64_t rx,
                       const Times& tm, const int64_t* sample_pod_ns) {
    // int, tx, then every sample: all convert with a valid bound or none does
    bool conv = sample_pod_ns != nullptr && static_cast<size_t>(v.h.count) + 2 <= s.pod.size();
    if (conv) {
        size_t ns = 0;
        s.pod[ns++] = static_cast<int64_t>(v.h.t_int_ns); s.pod[ns++] = static_cast<int64_t>(tx_pod);
        for (unsigned i = 0; i < v.h.count; i++) s.pod[ns++] = sample_pod_ns[i];
        conv = tm.convert_all(s.pod.data(), ns, s.boot.data());
    } else tm.failed = true;
    return emit(s, "podImu", conv,
        [&](cereal::Event::Builder& e) {
            auto m = e.initPodImu();
            m.setVersion(1);
            m.setPod(static_cast<uint8_t>(slot));
            m.setSide(side_enum(side));
            m.setSensor(v.h.sensor);
            m.setBatchSeq(v.h.batch_seq);
            m.setSeq(seq);
            m.setGyroFs(v.h.gyro_fs);
            m.setAccelFs(v.h.accel_fs);
            m.setTickInt(v.h.tick_int);
            m.setIntPodNs(v.h.t_int_ns);
            m.setTickPeriodPs(v.h.tick_period_ps);
            m.setFifoOverruns(v.h.fifo_overruns);
            m.setGroupDelayUs(v.h.group_delay_us);
            m.setTxPodNs(tx_pod);
            m.setTimesConverted(conv);
            if (conv) {
                m.setIntNs(u64(s.boot[0]));
                m.setTxNs(u64(s.boot[1]));
            }
            m.setRxNs(tm.rx_boot_ns());
            m.setSyncState(sync_enum(tm.state()));
            // the IMU clock's own term (envelope slack + tick [+ INT1 half-range]) is stampBoundNs, not part of the sync bound (5.7)
            m.setStampBoundNs(static_cast<uint64_t>(std::max<int64_t>(0, tm.stamp_bound_ns)));
            m.setTimeFlags(tm.flags);
            const unsigned n = v.h.count;
            const double gscale = (v.h.gyro_fs <= 4 ? kGyroDpsPerLsb[v.h.gyro_fs] : 0.0) * kDeg2Rad;
            const double ascale = (v.h.accel_fs <= 3 ? kAccelMgPerLsb[v.h.accel_fs] : 0.0) * 9.80665e-3;
            auto ticks = m.initSampleTicks(n);
            auto ns = m.initSampleNs(n);
            auto gyro = m.initGyro(3 * n);
            auto accel = m.initAccel(3 * n);
            for (unsigned i = 0; i < n; i++) {
                const pl_imu_rec r = pl::imu_at(v, i);
                ticks.set(i, r.tick);
                ns.set(i, conv ? u64(s.boot[2 + i]) : 0);
                for (unsigned a = 0; a < 3; a++) {
                    gyro.set(3 * i + a, static_cast<float>(static_cast<double>(r.gyro[a]) * gscale));
                    accel.set(3 * i + a, static_cast<float>(static_cast<double>(r.accel[a]) * ascale));
                }
            }
            m.setSyncBoundNs(conv ? tm.bound() : UINT64_MAX);   // after every conversion: the maximum over the stamps converted
        },
        [&](cereal::Event::Builder& e, uint64_t t) { e.getPodImu().setPubNs(t); });
}

int64_t Publisher::encode_idx(Scratch& s, const AuInfo& a, bool written, int32_t segment, uint64_t offset, int64_t written_ns, bool pre_start) {
    return emit(s, "podEncodeIdx", a.converted,
        [&](cereal::Event::Builder& e) {
            auto m = e.initPodEncodeIdx();
            m.setVersion(1);
            m.setPod(a.slot);
            m.setSide(side_enum(a.side));
            m.setCam(a.cam);
            m.setFrameId(a.frame_id);
            m.setAuSeq(a.au_seq);
            m.setSeq(a.seq);
            m.setCodec(a.codec == PL_CODEC_H264 ? cereal::PodEncodeIdx::Codec::H264 : cereal::PodEncodeIdx::Codec::H265);
            m.setFlags(a.flags);
            m.setWritten(written);
            m.setSegmentNum(written ? segment : -1);
            m.setFileOffset(written ? offset : 0);
            m.setLength(a.len);
            m.setWidth(a.width);
            m.setHeight(a.height);
            m.setSofPodNs(a.sof_pod);
            m.setEncPodNs(a.enc_pod);
            m.setTxPodNs(a.tx_pod);
            m.setTimesConverted(a.converted);
            m.setMidExposureValid(a.converted && a.mid_valid);
            m.setSofNs(a.sof_ns);
            m.setMidExposureNs(a.mid_valid ? a.mid_ns : 0);
            m.setEncNs(a.enc_ns);
            m.setTxNs(a.tx_ns);
            m.setRxNs(a.rx_ns);
            m.setWrittenNs(written ? u64(written_ns) : 0);
            m.setSyncState(sync_enum(a.sync_state));
            m.setSyncBoundNs(a.converted ? a.bound : UINT64_MAX);
            m.setStampBoundNs(a.stamp_bound);
            m.setTimeFlags(a.time_flags);
            m.setPreStart(!written && pre_start);
        },
        [&](cereal::Event::Builder& e, uint64_t t) { e.getPodEncodeIdx().setPubNs(t); });
}

// true when the record of this pod goes into the message being built now (and remembers that it did); only the publishing thread calls link_state
bool Publisher::factory_record_due(int slot, const PodSnapshot& p, int64_t now) {
    if (p.factory_state != 3 && p.factory_state != 4) {
        if (slot < static_cast<int>(factory_sent_.size())) factory_sent_[static_cast<size_t>(slot)].sent = false;   // no record: the next one is new again
        return false;
    }
    if (slot >= static_cast<int>(factory_sent_.size())) factory_sent_.resize(static_cast<size_t>(slot) + 1);
    FactorySent& f = factory_sent_[static_cast<size_t>(slot)];
    if (f.sent && f.crc == p.factory_crc && f.session == p.session_id && now - f.ns < kFactoryRepublishNs) return false;
    f.sent = true; f.crc = p.factory_crc; f.session = p.session_id; f.ns = now;
    return true;
}

int64_t Publisher::link_state(Scratch& s, const PodSnapshot* snaps, int n, int64_t adj) {
    int present = 0;
    for (int i = 0; i < n; i++) present += snaps[i].present;
    return emit(s, "podLinkState", true,
        [&](cereal::Event::Builder& e) {
            auto m = e.initPodLinkState();
            m.setVersion(1);
            m.setCommaAdjtimexFreq(adj);
            auto pods = m.initPods(static_cast<unsigned>(present));
            unsigned pi = 0;
            for (int i = 0; i < n; i++) {
                const PodSnapshot& p = snaps[i];
                if (!p.present) continue;
                auto o = pods[pi++];
                o.setSlot(static_cast<uint8_t>(i));
                o.setConnected(p.connected);
                o.setSerial(p.serial);
                o.setSide(side_enum(p.side));
                o.setListedInPreferences(p.listed);
                o.setCalibrationPresent(p.calibration);
                o.setName(p.name);
                o.setSwVersion(p.sw);
                o.setProtoVersion(p.proto);
                o.setProtoMinor(p.proto_minor);
                o.setSessionId(p.session_id);
                o.setHwRev(p.hw_rev);
                o.setBootCount(p.boot_count);
                o.setAppSha256Head(kj::arrayPtr(p.app_sha, 8));
                o.setFeatures(p.features);
                o.setUsbSpeed(p.usb_speed);
                o.setState(static_cast<cereal::PodLinkState::Pod::State>(p.state));
                o.setFaultBits(p.fault_bits);
                o.setAppliedConfigSeq(p.applied_seq);
                o.setConfigStatus(p.config_status);
                o.setConfigBadOffset(p.config_bad_offset);
                o.setProtocolMismatch(p.proto_mismatch);
                o.setDaemonProtoVersion(p.daemon_proto);
                o.setFactoryState(static_cast<cereal::PodLinkState::Pod::FactoryState>(p.factory_state));
                o.setFactoryCrc(p.factory_crc);
                if (factory_record_due(i, p, now_ns())) o.setFactoryRecord(kj::arrayPtr(p.factory_record, PL_FACTORY_RECORD_SIZE));   // only a record that verified, and only when new or due (see factory_sent_)
                {
                    auto ec = o.initEffectiveConfig();
                    ec.setValid(p.have_effective);
                    if (p.have_effective) {
                        const pl_config& c = p.effective;
                        ec.setConfigSeq(c.config_seq); ec.setMode(c.mode); ec.setStreams(c.streams); ec.setMlCamMask(c.ml_cam_mask);
                        ec.setMlEvery(c.ml_every); ec.setCamFps(c.cam_fps); ec.setVideoCodec(c.video_codec);
                        auto kb = ec.initVideoKbps(2);
                        kb.set(0, c.video_kbps[0]); kb.set(1, c.video_kbps[1]);
                        ec.setDetConf(c.det_conf); ec.setDetMax(c.det_max); ec.setImuOdrHz(c.imu_odr_hz);
                        ec.setImuBatchMs(c.imu_batch_ms); ec.setHostTimeoutMs(c.host_timeout_ms); ec.setSide(c.side);
                    }
                    auto rc = o.initRecording();
                    rc.setActive(p.rec.recording); rc.setSegment(p.rec.segment); rc.setDirectory(p.rec.directory);
                    auto fl = rc.initFiles(2);
                    fl.set(0, p.rec.files[0]); fl.set(1, p.rec.files[1]);
                    rc.setQueueDepth(p.rec.queue_depth); rc.setQueuePeak(p.rec.queue_peak); rc.setDropped(p.rec.dropped);
                    rc.setDiskErrors(p.rec.disk_errors); rc.setPartialWrites(p.rec.partial_writes);
                    rc.setBackoffSkipped(p.rec.backoff_skipped); rc.setBackingOff(p.rec.backing_off);
                    rc.setNotStarted(p.rec.not_started); rc.setGranted(p.rec.granted);
                }
                o.setRecoveryStep(static_cast<cereal::PodLinkState::Pod::RecoveryStep>(p.recovery));
                o.setLinkUpCount(p.link_up_count);
                o.setLastRxNs(p.last_rx_ns);   // UINT64_MAX: no value (never the link-clock time)
                auto h = o.initHealth();
                h.setValid(p.health_valid);
                if (p.health_valid) {
                    const pl_health& w = p.health;
                    h.setRxNs(p.health_rx_ns);
                    h.setUptimeS(w.uptime_s);
                    h.setCpuTempC(static_cast<float>(w.cpu_temp_c10) / 10.0f);
                    h.setCpuLoadPct(w.cpu_load_pct);
                    h.setNpuLoadPct(w.npu_load_pct);
                    h.setMemAvailableKb(w.mem_available_kb);
                    h.setCmaFreeKb(w.cma_free_kb);
                    auto fps = h.initCamFps(2); fps.set(0, w.cam_fps_c10[0] / 10.0f); fps.set(1, w.cam_fps_c10[1] / 10.0f);
                    auto gaps = h.initIspGaps(2); gaps.set(0, w.isp_gaps[0]); gaps.set(1, w.isp_gaps[1]);
                    auto mlr = h.initMlReplaced(4); for (unsigned k = 0; k < 4; k++) mlr.set(k, w.ml_replaced[k]);
                    auto kb = h.initVideoKbpsNow(2); kb.set(0, w.video_kbps_now[0]); kb.set(1, w.video_kbps_now[1]);
                    auto vd = h.initVideoDropped(2); vd.set(0, w.video_dropped[0]); vd.set(1, w.video_dropped[1]);
                    auto rd = h.initRtDropped(5); for (unsigned k = 0; k < 5; k++) rd.set(k, w.rt_dropped[k]);
                    h.setRtQueuePeak(w.rt_queue_peak);
                    h.setVideoQueuePeak(w.video_queue_peak);
                    h.setImuOverruns(w.imu_overruns);
                    h.setCrcErrors(w.crc_errors);
                    h.setAdjtimexFreq(w.adjtimex_freq);
                    h.setThrottleLevel(w.throttle_level);
                }
                auto sy = o.initSync();
                const pl::SyncEstimate& se = p.sync;
                sy.setState(sync_enum(static_cast<uint8_t>(se.state)));
                sy.setOffsetNs(static_cast<int64_t>(llround(se.offset_ns)));
                sy.setDriftPpb(se.drift * 1e9);
                sy.setTRefNs(u64(se.t_ref_ns));            // the display line: link clock (CLOCK_MONOTONIC_RAW)
                sy.setBoundNs(se.valid && se.bound_ns != pl::kBoundInvalid ? static_cast<uint64_t>(se.bound_ns) : UINT64_MAX);
                sy.setSigmaNs(static_cast<float>(se.sigma_ns));
                sy.setAsymmetryNs(p.asymmetry_ns);
                sy.setExchanges(se.exchanges);
                sy.setAcceptedBins(static_cast<uint16_t>(se.bins_held));   // kept for readers of the old layout: bins in the window
                sy.setRejectedBins(0);
                sy.setStepCount(se.steps);   // the estimator counts its own discards (a violation is a step); not added again
                sy.setLastAcceptedNs(u64(se.last_sample_ns));
                sy.setModelViolations(se.model_violations);
                sy.setTxRegressions(se.tx_regressions);
                sy.setEMapNs(static_cast<uint32_t>(std::min<int64_t>(std::max<int64_t>(0, p.e_map_ns), UINT32_MAX)));
                sy.setMapJumps(p.map_jumps);
                sy.setMapAmbiguous(p.map_ambiguous);
                sy.setMapConflicts(p.map_conflicts);
                sy.setMapUnconverted(p.map_unconverted);
                sy.setMapReadingsDropped(p.map_readings_dropped);
                sy.setMapConvertRefused(p.map_convert_refused);
                sy.setRxStampMissing(p.rx_stamp_missing);
                sy.setMapArrivalConversions(p.map_arrival_conversions);
                auto bl = sy.initBins(static_cast<unsigned>(p.n_bins));
                for (int b = 0; b < p.n_bins; b++) {
                    const auto& r = p.bins[b];
                    auto bo = bl[static_cast<unsigned>(b)];
                    bo.setTBinNs(u64(r.t_start_ns));
                    bo.setHasDown(r.has_d);
                    bo.setDownMinNs(r.has_d ? r.dd : 0);
                    bo.setDownT1Ns(r.has_d ? u64(r.td) : 0);
                    bo.setDownCount(r.nd);
                    bo.setHasUp(r.has_u);
                    bo.setUpMaxNs(r.has_u ? r.uu : 0);
                    bo.setUpRxNs(r.has_u ? u64(r.tu) : 0);
                    bo.setUpCount(r.nu);
                    bo.setAccepted(r.accepted);
                }
                auto cams = o.initCameras(p.n_cams);
                for (unsigned c = 0; c < p.n_cams; c++) {
                    const pl_tlv_sensor& t = p.sensors[c];
                    auto co = cams[c];
                    co.setCam(t.cam);
                    co.setPosition(t.position ? cereal::PodLinkState::Pod::Camera::Position::REAR : cereal::PodLinkState::Pod::Camera::Position::FORWARD);
                    co.setRunning(p.cam_running[c]);
                    co.setWidth(t.width); co.setHeight(t.height); co.setFps(t.fps);
                    co.setLineTimeNs(t.line_time_ns); co.setSofToRow0Ns(t.sof_to_row0_ns);
                    co.setRowsPerOutputRowQ8(t.rows_per_output_row_q8);
                    char nm[17];
                    memcpy(nm, t.name, 16);
                    nm[16] = 0;
                    co.setName(nm);
                }
                auto st = o.initStreams(kNumStreams);
                for (int k = 0; k < kNumStreams; k++) {
                    const StreamSnap& q = p.streams[k];
                    auto so = st[static_cast<unsigned>(k)];
                    so.setKind(static_cast<cereal::PodLinkState::Pod::Stream::Kind>(stream_kind(k)));
                    so.setCam(static_cast<int8_t>(stream_cam(k)));
                    so.setStale(q.stale);
                    so.setWindowS(10.0f);
                    so.setCount(q.count);
                    so.setLost(q.lost);
                    so.setTotalCount(q.total_count);
                    so.setTotalLost(q.total_lost);
                    so.setMeasuredHz(q.hz);
                    auto t = so.initTotal(); t.setP50Ns(q.total[0]); t.setP95Ns(q.total[1]); t.setP99Ns(q.total[2]); t.setMaxNs(q.total[3]);
                    auto l = so.initLink(); l.setP50Ns(q.link[0]); l.setP95Ns(q.link[1]); l.setP99Ns(q.link[2]); l.setMaxNs(q.link[3]);
                    so.setTotalValid(q.total_valid); so.setLinkValid(q.link_valid);
                    so.setSofJitterStdNs(q.sof_std); so.setSofJitterMaxNs(q.sof_max);
                    so.setRxJitterStdNs(q.rx_std); so.setRxJitterMaxNs(q.rx_max);
                }
                auto lo = o.initLoss();
                lo.setRtSeqGaps(p.rt_seq_gaps); lo.setBulkSeqGaps(p.bulk_seq_gaps); lo.setFrameIdGaps(p.frame_id_gaps);
                lo.setMissingDetections(p.missing_det); lo.setMissingLanes(p.missing_lane); lo.setAuSeqGaps(p.au_seq_gaps);
                lo.setBatchSeqGaps(p.batch_seq_gaps); lo.setTickDiscontinuities(p.tick_discont); lo.setCrcErrors(p.crc_errors);
                lo.setResyncs(p.resyncs); lo.setVideoBeforeKeyframe(p.video_before_key); lo.setWriterDropped(p.writer_dropped);
                o.setGreyState(p.grey_state); o.setGreyRequested(p.grey_requested); o.setGreyDelivered(p.grey_delivered);
                o.setGreyRefused(p.grey_refused); o.setGreyNoTime(p.grey_no_time);
            }
        },
        [&](cereal::Event::Builder&, uint64_t) {});
}

}  // namespace podlinkd
