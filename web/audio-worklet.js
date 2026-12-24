/* AudioWorklet player for the /api/audio.ws PCM stream.
 * Expects interleaved stereo int16 little-endian frames at 48 kHz (20 ms chunks)
 * and plays them with a small queue plus gentle clock-drift correction. */
class PcmPlayer extends AudioWorkletProcessor {
  constructor() {
    super();
    this.capacity = 48000 * 2; // 2 seconds of frames
    this.left = new Float32Array(this.capacity);
    this.right = new Float32Array(this.capacity);
    this.read = 0;
    this.write = 0;
    this.count = 0;
    this.frac = 0;
    this.rate = 1;
    this.started = false;
    this.underruns = 0;
    this.droppedFrames = 0;
    this.targetMs = 60;
    this.lastStats = 0;
    this.port.onmessage = (event) => {
      const data = event.data;
      if (data instanceof ArrayBuffer) {
        this.push(data);
      } else if (data && data.type === "reset") {
        this.reset();
      } else if (data && data.type === "target") {
        this.targetMs = Math.max(10, Math.min(500, Number(data.ms) || 60));
      }
    };
  }

  reset() {
    this.read = this.write = this.count = 0;
    this.frac = 0;
    this.rate = 1;
    this.started = false;
  }

  push(buffer) {
    const pcm = new Int16Array(buffer);
    const frames = pcm.length >> 1;
    if (frames <= 0) return;
    if (this.count + frames > this.capacity) {
      const drop = this.count + frames - this.capacity;
      this.read = (this.read + drop) % this.capacity;
      this.count -= drop;
      this.droppedFrames += drop;
    }
    let w = this.write;
    for (let i = 0; i < frames; i++) {
      this.left[w] = pcm[i * 2] / 32768;
      this.right[w] = pcm[i * 2 + 1] / 32768;
      w = (w + 1) % this.capacity;
    }
    this.write = w;
    this.count += frames;
  }

  process(inputs, outputs) {
    const out = outputs[0];
    const left = out[0];
    const right = out[1] || out[0];
    const needed = left.length;
    if (!this.started) {
      if (this.count >= (this.targetMs * 48)) {
        this.started = true;
      } else {
        left.fill(0);
        if (right !== left) right.fill(0);
        return true;
      }
    }
    // Gentle drift correction: steer playback rate by queue depth (±0.2%).
    const queueMs = this.count / 48;
    const correction = Math.max(-0.002, Math.min(0.002, (queueMs - this.targetMs) * 0.0002));
    this.rate += (1 + correction - this.rate) * 0.01;
    let filled = 0;
    while (filled < needed) {
      if (this.count < 2) {
        this.underruns += 1;
        this.started = false;
        break;
      }
      const idx0 = this.read;
      const idx1 = (idx0 + 1) % this.capacity;
      const l0 = this.left[idx0];
      const r0 = this.right[idx0];
      left[filled] = l0 + (this.left[idx1] - l0) * this.frac;
      right[filled] = r0 + (this.right[idx1] - r0) * this.frac;
      filled += 1;
      this.frac += this.rate;
      const advance = Math.floor(this.frac);
      if (advance > 0) {
        this.frac -= advance;
        this.read = (this.read + advance) % this.capacity;
        this.count -= advance;
      }
    }
    if (right !== left && filled < needed) right.fill(0, filled);
    if (filled < needed) left.fill(0, filled);
    if (currentTime - this.lastStats >= 0.5) {
      this.lastStats = currentTime;
      this.port.postMessage({
        queueMs: Math.round((this.count / 48) * 10) / 10,
        targetMs: this.targetMs,
        rate: Math.round(this.rate * 100000) / 100000,
        underruns: this.underruns,
        droppedMs: Math.round((this.droppedFrames / 48) * 10) / 10,
      });
    }
    return true;
  }
}

registerProcessor("pcm-player", PcmPlayer);
