// Camera pictures.  Chrome decodes the recording's own HEVC bytes, one group (key picture .. the picture before the next key)
// at a time; a picture is known by its index in the server's picture table, never by counting decoder outputs.
// Where Chrome cannot decode, the server sends single JPEG pictures ("slow picture mode").
"use strict";

// picture table row: [t, segment, offset, length, frame_id, key]
class CameraSource {
  constructor({ rec, cam, pictures, codec, slow, width, onPicture, onSlow }) {
    Object.assign(this, { rec, cam, pics: pictures, codec, onPicture, onSlow });
    this.slow = !!slow || typeof VideoDecoder === "undefined";
    this.width = width || 960;
    this.groups = new Map();        // first picture index -> {frames: Map(i -> ImageBitmap | "damaged"), done, used}
    this.wanted = [];
    this.target = -1;
    this.busy = false;
    this.closed = false;
    this.failures = 0;
    this.decoder = null;
    this.sink = null;
    this.tick = 0;
    if (this.slow && onSlow) onSlow();
  }

  groupStart(i) {
    if (this.slow) return i;
    const p = this.pics;
    while (i > 0 && !p[i][5] && p[i - 1][1] === p[i][1]) i--;
    return i;
  }

  groupEnd(start) {
    if (this.slow) return start;
    const p = this.pics;
    let k = start + 1;
    while (k < p.length && p[k][1] === p[start][1] && !p[k][5]) k++;
    return k - 1;
  }

  // ImageBitmap, "damaged", or null (not decoded yet)
  get(i) {
    const g = this.groups.get(this.groupStart(i));
    if (!g) return null;
    g.used = ++this.tick;
    return g.frames.get(i) || (g.done ? "damaged" : null);
  }

  // pictures in order of importance; replaces the earlier wish list, so stale requests are dropped
  want(indices) {
    const starts = [];
    for (const i of indices) {
      if (i === null || i === undefined || i < 0 || i >= this.pics.length) continue;
      const s = this.groupStart(i);
      if (!starts.includes(s)) starts.push(s);
    }
    this.wanted = starts;
    this.target = indices[0] ?? -1;
    this.pump();
  }

  setWidth(w) {
    w = Math.max(320, Math.min(1920, Math.round(w)));
    if (w > this.width * 1.25 || w < this.width * 0.6) {
      this.width = w;
      if (!this.busy) this.clear();
      else this.stale = true;
    }
  }

  clear() {
    for (const g of this.groups.values()) for (const f of g.frames.values()) if (f.close) f.close();
    this.groups.clear();
    this.stale = false;
  }

  close() {
    this.closed = true;
    this.wanted = [];
    this.clear();
    if (this.decoder && this.decoder.state !== "closed") this.decoder.close();
  }

  evict() {
    const cap = this.slow ? 60 : Math.max(8, this.wanted.length + 3);
    if (this.groups.size <= cap) return;
    const old = [...this.groups.entries()].filter(([s]) => !this.wanted.includes(s)).sort((a, b) => a[1].used - b[1].used);
    for (const [s, g] of old.slice(0, this.groups.size - cap)) {
      for (const f of g.frames.values()) if (f.close) f.close();
      this.groups.delete(s);
    }
  }

  async pump() {
    if (this.busy || this.closed) return;
    const start = this.wanted.find((s) => !this.groups.get(s)?.done);
    if (start === undefined) return;
    this.busy = true;
    const g = { frames: new Map(), done: false, used: ++this.tick };
    this.groups.set(start, g);
    try {
      if (this.slow) await this.fetchJpeg(start, g);
      else await this.decodeGroup(start, g);
    } catch (e) {
      console.warn(`${this.cam} picture ${start}: ${e.message || e}`);
    }
    g.done = true;
    this.busy = false;
    if (this.closed) { for (const f of g.frames.values()) if (f.close) f.close(); return; }
    if (this.stale) this.clear();
    else this.evict();
    this.onPicture();
    this.pump();
  }

  async fetchJpeg(i, g) {
    const r = await fetch(`/api/rec/${encodeURIComponent(this.rec)}/frame.jpg?cam=${this.cam}&i=${i}&w=${Math.min(this.width, 960)}`);
    if (!r.ok) return;
    g.frames.set(i, await createImageBitmap(await r.blob()));
  }

  async openDecoder() {
    if (this.decoder && this.decoder.state === "configured") return true;
    const config = { codec: this.codec, optimizeForLatency: true };
    let support;
    try { support = (await VideoDecoder.isConfigSupported(config)).supported; } catch { support = false; }
    if (!support) return false;
    this.decoder = new VideoDecoder({
      output: (frame) => this.sink ? this.sink(frame) : frame.close(),
      error: (e) => console.warn(`${this.cam} decoder: ${e.message}`),
    });
    this.decoder.configure(config);
    return true;
  }

  goSlow() {
    this.slow = true;
    this.clear();
    this.wanted = [];
    if (this.onSlow) this.onSlow();
  }

  async decodeGroup(start, g) {
    if (!(await this.openDecoder())) return this.goSlow();
    const p = this.pics, end = this.groupEnd(start);
    if (!p[start][5]) return;                                   // no key picture: nothing of this group can be decoded
    const width = this.width, height = Math.round(width * 9 / 16), pending = [];
    this.sink = (frame) => {
      const i = frame.timestamp;
      pending.push(createImageBitmap(frame, { resizeWidth: width, resizeHeight: height, resizeQuality: "low" })
        .then((bm) => { g.frames.set(i, bm); if (i === this.target || i % 4 === 0) this.onPicture(); })
        .catch(() => {})
        .finally(() => frame.close()));
    };
    // up to the wanted picture in one request and on to the decoder, then the rest of the group: a jump shows sooner
    const cut = this.target >= start && this.target < end ? this.target : end;
    let fed = 0;
    try {
      for (const [a, b] of cut < end ? [[start, cut], [cut + 1, end]] : [[start, end]]) {
        const base = p[a][2], length = p[b][2] + p[b][3] - base;
        const r = await fetch(`/api/rec/${encodeURIComponent(this.rec)}/video?cam=${this.cam}&seg=${p[a][1]}&offset=${base}&length=${length}`);
        if (!r.ok) break;
        const data = new Uint8Array(await r.arrayBuffer());
        let i = a;
        for (; i <= b; i++) {
          const at = p[i][2] - base;
          if (at < 0 || at + p[i][3] > data.length) break;      // the file is shorter than the log says
          this.decoder.decode(new EncodedVideoChunk({ type: i === start ? "key" : "delta", timestamp: i, data: data.subarray(at, at + p[i][3]) }));
          fed++;
        }
        if (i <= b || this.closed) break;                       // the delta chain is broken from here on
      }
      await this.decoder.flush();
    } finally {
      await Promise.all(pending);
      this.sink = null;
      if (g.frames.size) this.failures = 0;
      else if (fed && ++this.failures >= 3) this.goSlow();      // supported on paper, but nothing comes out (a cut file feeds nothing)
    }
  }
}
