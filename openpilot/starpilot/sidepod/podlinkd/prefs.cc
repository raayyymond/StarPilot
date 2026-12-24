#include "prefs.h"

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <set>
#include <string>
#include <vector>

#include "json11/json11.hpp"

namespace podlinkd {
namespace {

constexpr size_t kMaxBytes = 8192;
constexpr int kMaxPrefPods = 8;

bool word_ok(const std::string& s, const char* suffix) {
    // [A-Za-z0-9_-]{1,64} followed by the literal suffix
    const size_t sl = strlen(suffix);
    if (s.size() < sl + 1 || s.size() > 64 + sl || s.compare(s.size() - sl, sl, suffix) != 0) return false;
    for (size_t i = 0; i + sl < s.size(); i++) {
        const char c = s[i];
        if (!(isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-')) return false;
    }
    return true;
}

bool as_int(const json11::Json& j, int64_t lo, int64_t hi, int64_t* out) {
    if (!j.is_number()) return false;
    const double d = j.number_value();
    if (!(d == floor(d)) || d < static_cast<double>(lo) || d > static_cast<double>(hi)) return false;
    *out = static_cast<int64_t>(d);
    return true;
}

// json11 parses every number to a double and keeps one value for a repeated key; preferences.py (json.loads with a
// duplicate-key hook, `type(x) is int`) rejects both. This scan of the raw text applies the same two rules: no key
// repeated within an object (compared after unescaping), and no number token with a fraction or an exponent
// (1.0 and 5e5 are floats, not integers). It does not validate the rest of the syntax: json11 does that.
void append_utf8(std::string* out, uint32_t cp) {
    if (cp < 0x80) out->push_back(static_cast<char>(cp));
    else if (cp < 0x800) { out->push_back(static_cast<char>(0xC0 | (cp >> 6))); out->push_back(static_cast<char>(0x80 | (cp & 0x3F))); }
    else { out->push_back(static_cast<char>(0xE0 | (cp >> 12))); out->push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F))); out->push_back(static_cast<char>(0x80 | (cp & 0x3F))); }
}

bool strict_scan(const std::string& r) {
    std::vector<std::set<std::string>> keys;   // one set per open object
    std::vector<char> ctx;                     // 'o' or 'a'
    bool expect_key = false;
    const size_t n = r.size();
    for (size_t i = 0; i < n;) {
        const char c = r[i];
        if (c == '"') {
            std::string v;
            i++;
            for (; i < n && r[i] != '"'; i++) {
                if (r[i] != '\\') { v.push_back(r[i]); continue; }
                if (++i >= n) return false;
                switch (r[i]) {
                    case 'n': v.push_back('\n'); break;
                    case 't': v.push_back('\t'); break;
                    case 'r': v.push_back('\r'); break;
                    case 'b': v.push_back('\b'); break;
                    case 'f': v.push_back('\f'); break;
                    case 'u': {
                        if (i + 4 >= n) return false;
                        uint32_t cp = 0;
                        for (int k = 1; k <= 4; k++) {
                            const char h = r[i + static_cast<size_t>(k)];
                            cp = cp * 16 + static_cast<uint32_t>(h >= '0' && h <= '9' ? h - '0' : (h | 32) >= 'a' && (h | 32) <= 'f' ? (h | 32) - 'a' + 10 : 0);
                        }
                        append_utf8(&v, cp);
                        i += 4;
                        break;
                    }
                    default: v.push_back(r[i]);
                }
            }
            if (i >= n) return false;
            i++;
            if (expect_key && !ctx.empty() && ctx.back() == 'o') {
                if (!keys.back().insert(v).second) return false;   // duplicate key
                expect_key = false;
            }
            continue;
        }
        if (c == '{') { ctx.push_back('o'); keys.emplace_back(); expect_key = true; }
        else if (c == '[') { ctx.push_back('a'); expect_key = false; }
        else if (c == '}' || c == ']') { if (ctx.empty()) return false; if (ctx.back() == 'o') keys.pop_back(); ctx.pop_back(); expect_key = false; }
        else if (c == ',') expect_key = !ctx.empty() && ctx.back() == 'o';
        else if (c == '-' || (c >= '0' && c <= '9')) {
            size_t j = i;
            while (j < n && (r[j] == '-' || r[j] == '+' || r[j] == '.' || r[j] == 'e' || r[j] == 'E' || (r[j] >= '0' && r[j] <= '9'))) {
                if (r[j] == '.' || r[j] == 'e' || r[j] == 'E') return false;   // a float token where only integers exist
                j++;
            }
            i = j;
            continue;
        }
        i++;
    }
    return ctx.empty();
}

bool in(const std::string& v, std::initializer_list<const char*> opts) {
    for (const char* o : opts) if (v == o) return true;
    return false;
}

}  // namespace

PrefsFile read_prefs_file(const std::string& path, std::string* raw) {
    raw->clear();
    const int fd = open(path.c_str(), O_RDONLY | O_NONBLOCK | O_NOFOLLOW | O_CLOEXEC);
    if (fd < 0) return errno == ENOENT ? PrefsFile::kAbsent : PrefsFile::kUnreadable;
    struct stat st = {};
    bool ok = fstat(fd, &st) == 0 && S_ISREG(st.st_mode);
    char buf[kMaxBytes + 1];
    size_t n = 0;
    while (ok && n < sizeof buf) {
        const ssize_t k = read(fd, buf + n, sizeof buf - n);
        if (k == 0) break;
        if (k < 0) ok = errno == EINTR;
        else n += static_cast<size_t>(k);
    }
    close(fd);
    if (!ok || n > kMaxBytes) return PrefsFile::kUnreadable;
    raw->assign(buf, n);
    return PrefsFile::kRead;
}

bool parse_prefs(const std::string& raw, Prefs* out) {
    *out = Prefs();
    if (raw.empty() || raw.size() > kMaxBytes) return false;
    std::string err;
    if (!strict_scan(raw)) return false;
    const json11::Json j = json11::Json::parse(raw, err);
    if (!err.empty() || !j.is_object()) return false;
    const auto& o = j.object_items();
    static const char* keys[] = {"version", "enabled", "mode", "video", "codec", "ml", "imu", "linkBudgetKbps", "blockLaneChange",
                                 "asymmetryNs", "pods"};
    const bool has_cal = o.count("asymmetryCalibrated") != 0;   // the one optional key (absent = false)
    if (o.size() != sizeof keys / sizeof keys[0] + (has_cal ? 1 : 0)) return false;
    for (const char* k : keys) if (!o.count(k)) return false;
    if (has_cal && !o.at("asymmetryCalibrated").is_bool()) return false;
    Prefs p;
    int64_t v = 0;
    if (!as_int(o.at("version"), 1, 1, &v)) return false;
    for (const char* k : {"enabled", "ml", "imu", "blockLaneChange"}) if (!o.at(k).is_bool()) return false;
    if (!o.at("mode").is_string() || !o.at("video").is_string() || !o.at("codec").is_string()) return false;
    p.mode = o.at("mode").string_value(); p.video = o.at("video").string_value(); p.codec = o.at("codec").string_value();
    if (!in(p.mode, {"auto", "standby", "active"}) || !in(p.video, {"off", "record", "high", "max"}) || !in(p.codec, {"h264", "h265"})) return false;
    p.enabled = o.at("enabled").bool_value(); p.ml = o.at("ml").bool_value(); p.imu = o.at("imu").bool_value();
    p.block_lane_change = o.at("blockLaneChange").bool_value();
    if (!as_int(o.at("linkBudgetKbps"), 1000, 320000, &v)) return false;
    p.link_budget_kbps = v == kOldDefaultLinkBudgetKbps ? kDefaultLinkBudgetKbps : static_cast<int>(v);   // as preferences.py
    if (!as_int(o.at("asymmetryNs"), -1000000, 1000000, &v)) return false;
    p.asymmetry_ns = v;
    p.asymmetry_calibrated = has_cal && o.at("asymmetryCalibrated").bool_value();
    if (!o.at("pods").is_object() || o.at("pods").object_items().size() > static_cast<size_t>(kMaxPrefPods)) return false;
    std::set<uint8_t> sides;
    for (const auto& kv : o.at("pods").object_items()) {   // std::map: sorted by serial
        if (!word_ok(kv.first, "")) return false;
        const auto& e = kv.second;
        if (!e.is_object() || e.object_items().size() != 2 || !e.object_items().count("side") || !e.object_items().count("calibration")) return false;
        PodPref pp;
        pp.serial = kv.first;
        const auto& side = e["side"];
        if (!side.is_string() || !in(side.string_value(), {"left", "right"})) return false;
        pp.side = side.string_value() == "left" ? 1 : 2;
        const auto& cal = e["calibration"];
        if (cal.is_string()) { if (!word_ok(cal.string_value(), ".json")) return false; pp.calibration = cal.string_value(); }
        else if (!cal.is_null()) return false;
        if (!sides.insert(pp.side).second) return false;   // one pod per side
        p.pods.push_back(pp);
    }
    p.valid = true;
    *out = p;
    return true;
}

int preset_kbps(const std::string& video) {
    if (video == "record") return 4000;
    if (video == "high") return 12000;
    if (video == "max") return 80000;
    return 0;
}

PodConfig compute_config(const Settings& s, const PodPref* pref, const pl::Caps& caps, int sharing_pods, unsigned pod_minor) {
    PodConfig r;
    pl_config c = pl::config_default();
    c.side = pref ? pref->side : 0;
    const Prefs& p = s.prefs;
    const bool want = p.valid && p.enabled && pref &&
                      (p.mode == "active" || (p.mode == "auto" && s.onroad));
    if (!want) { r.cfg = c; return r; }
    r.active = true;
    c.mode = PL_MODE_ACTIVE;
    uint32_t streams = 0;
    // video: preset, codec the pod can do, bitrate within the link budget shared by the listed pods
    // `max` needs a pod of protocol minor 1 (HELLO PROTO_MINOR): an older one rejects a whole CONFIG_SET with 80000 kbps or GOP 1, so it
    // gets what `max` was before (25000 kbps, VBR, GOP 20).
    const bool all_key = p.video == "max" && pod_minor >= 1;
    const int kbps = p.video == "max" && !all_key ? 25000 : preset_kbps(p.video);
    unsigned codec = p.codec == "h264" ? PL_CODEC_H264 : PL_CODEC_H265;
    const bool h264 = caps.features & PL_FEAT_H264, h265 = caps.features & PL_FEAT_H265;
    if (codec == PL_CODEC_H265 && !h265 && h264) codec = PL_CODEC_H264;
    else if (codec == PL_CODEC_H264 && !h264 && h265) codec = PL_CODEC_H265;
    const bool codec_ok = codec == PL_CODEC_H264 ? h264 : h265;
    if (kbps > 0 && codec_ok) {
        // divided among the connected assigned pods (not the listed ones); 2 cameras per pod, ML + IMU take about 2 Mbit/s
        // each. In steady state the sum over the pods does not exceed the budget (for one service tick while a second pod becomes active,
        // the first pod still runs on its old larger share: open product question); a share below the encoder's minimum means no video at all.
        const int npods = std::max(1, std::min(sharing_pods, kMaxPrefPods));
        const int64_t share = (static_cast<int64_t>(p.link_budget_kbps) - 2000ll * npods) / (2 * npods);
        if (share >= static_cast<int64_t>(PL_CFG_KBPS_MIN)) {
            const int use = static_cast<int>(std::min<int64_t>({static_cast<int64_t>(kbps), share, static_cast<int64_t>(PL_CFG_KBPS_MAX)}));
            c.video_codec = static_cast<uint8_t>(codec);
            c.video_kbps[0] = c.video_kbps[1] = static_cast<uint32_t>(std::max<int>(use, static_cast<int>(PL_CFG_KBPS_MIN)));
            if (all_key) { c.video_rc = 0; c.video_gop = 1; }   // CBR, every picture a keyframe
            if (caps.num_cams >= 1) streams |= PL_STREAM_VIDEO0;
            if (caps.num_cams >= 2) streams |= PL_STREAM_VIDEO1;
        }
    }
    if (p.ml) {
        if (caps.features & PL_FEAT_DET) streams |= PL_STREAM_DET;
        if ((caps.features & PL_FEAT_LANE) && c.side != 0) streams |= PL_STREAM_LANE;
    }
    if (p.imu && (caps.features & PL_FEAT_IMU)) streams |= PL_STREAM_IMU;
    c.streams = static_cast<uint8_t>(streams);
    c.ml_cam_mask = static_cast<uint8_t>((1u << std::min<unsigned>(caps.num_cams, 8)) - 1u);
    r.cfg = c;
    return r;
}

}  // namespace podlinkd
