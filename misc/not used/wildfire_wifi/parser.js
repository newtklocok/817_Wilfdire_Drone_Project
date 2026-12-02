/*
 * Wire format over Wi-Fi and USB serial: ASCII <body>*<XOR as two hex digits>\n
 * T,seq,threshold,alert,maxTemp,gpsFix,lat,lon,sats,uptime,reqAck,hw,grid
 * P,photoId,chunkIndex,chunkTotal,base64
 * C,threshold,photoReq,photoId,idx;idx;idx
 */
const MAX_LINE_BYTES = 900; // Includes the newline.
const MAX_PHOTO_CHUNKS = 2000;
const PHOTO_CHUNK_BYTES = 600;
const UINT32_MAX = 0xFFFFFFFF;

function xorChecksum(text) {
  let checksum = 0;
  for (let i = 0; i < text.length; i++) checksum ^= text.charCodeAt(i);
  return checksum;
}

function addChecksum(body) {
  const checksum = xorChecksum(body).toString(16).toUpperCase().padStart(2, '0');
  return body + '*' + checksum;
}

function parseLine(raw) {
  if (typeof raw !== 'string') return { ok: false, error: 'expected a text line' };
  const line = raw.replace(/\r?\n$/, '').replace(/\r$/, '');
  if (line.length >= MAX_LINE_BYTES || !/^[\x20-\x7E]+$/.test(line)) {
    return { ok: false, error: 'bad line length or characters' };
  }

  const star = line.lastIndexOf('*');
  if (star < 0) return { ok: false, error: 'no checksum' };

  const body = line.slice(0, star);
  const given = line.slice(star + 1);
  if (!/^[0-9A-Fa-f]{2}$/.test(given)) return { ok: false, error: 'bad checksum field' };
  if (parseInt(given, 16) !== xorChecksum(body)) return { ok: false, error: 'checksum mismatch' };

  const fields = body.split(',');
  switch (fields[0]) {
    case 'T': return parseTelemetry(fields);
    case 'P': return parsePhotoChunk(fields);
    default: return { ok: false, error: 'unknown line type "' + fields[0] + '"' };
  }
}

function readUint(text, max = UINT32_MAX) {
  if (!/^\d{1,10}$/.test(text)) return NaN;
  const value = Number(text);
  return value <= max ? value : NaN;
}

function readDecimal(text) {
  const value = /^-?\d+(?:\.\d+)?$/.test(text) ? Number(text) : NaN;
  return Number.isFinite(value) ? value : NaN;
}

function parseTelemetry(f) {
  if (f.length !== 13) return { ok: false, error: 'telemetry: expected 13 fields, got ' + f.length };
  const seq = readUint(f[1]);
  const threshold = readDecimal(f[2]);
  const alert = readUint(f[3], 1);
  const maxTemp = readDecimal(f[4]);
  const gpsFix = readUint(f[5], 1);
  const lat = readDecimal(f[6]);
  const lon = readDecimal(f[7]);
  const sats = readUint(f[8]);
  const uptime = readUint(f[9]);
  const reqAck = readUint(f[10]);
  const hw = readUint(f[11], 255);

  if (![seq, threshold, alert, maxTemp, gpsFix, lat, lon, sats, uptime, reqAck, hw].every(Number.isFinite) ||
      threshold <= 0 || threshold > 120 || Math.abs(lat) > 90 || Math.abs(lon) > 180) {
    return { ok: false, error: 'telemetry: invalid numeric field' };
  }
  const gridHex = f[12];
  if (!/^[0-9A-Fa-f]{128}$/.test(gridHex)) return { ok: false, error: 'telemetry: bad thermal grid' };

  const grid = []; // Row-major temperatures, in 0.5 °C steps.
  for (let i = 0; i < 64; i++) {
    grid.push(parseInt(gridHex.slice(i * 2, i * 2 + 2), 16) / 2);
  }
  return {
    ok: true, type: 'telemetry', seq, threshold, alert: alert === 1, maxTemp,
    gpsFix: gpsFix === 1, lat, lon, sats, uptime, reqAck,
    hw: { thermal: !!(hw & 1), camera: !!(hw & 2), sd: !!(hw & 4) },
    grid
  };
}

function parsePhotoChunk(f) {
  if (f.length !== 5) return { ok: false, error: 'photo chunk: expected 5 fields, got ' + f.length };
  const photoId = readUint(f[1]);
  const index = readUint(f[2], MAX_PHOTO_CHUNKS - 1);
  const total = readUint(f[3], MAX_PHOTO_CHUNKS);
  if (!(photoId > 0 && index < total)) return { ok: false, error: 'photo chunk: bad numbers' };

  try {
    const bytes = atob(f[4]);
    if (!bytes.length || bytes.length > PHOTO_CHUNK_BYTES || btoa(bytes) !== f[4]) {
      return { ok: false, error: 'photo chunk: bad base64' };
    }
    return {
      ok: true, type: 'photoChunk', photoId, index, total,
      bytes: Uint8Array.from(bytes, c => c.charCodeAt(0))
    };
  } catch {
    return { ok: false, error: 'photo chunk: bad base64' };
  }
}

function buildCommand(threshold, photoReq, photoId, missingIndexes) {
  return addChecksum('C,' + Number(threshold).toFixed(1) + ',' + photoReq + ',' + photoId +
                     ',' + missingIndexes.join(';')) + '\n';
}

class PhotoAssembler {
  constructor() {
    this.reset();
  }

  reset() {
    this.photoId = 0;
    this.total = 0;
    this.chunks = [];
    this.received = 0;
    this.maxIndex = -1;
    this.lastChunkAt = 0;
  }

  addChunk(chunk, nowMs) {
    if (chunk.photoId !== this.photoId) {
      // Ignore delayed chunks from earlier photos, including at uint32 rollover.
      if (this.photoId && ((chunk.photoId - this.photoId) >>> 0) >= 0x80000000) return false;
      this.reset();
      this.photoId = chunk.photoId;
      this.total = chunk.total;
      this.chunks = new Array(chunk.total).fill(null);
    }
    if (chunk.total !== this.total || this.chunks[chunk.index] !== null) return false;

    this.chunks[chunk.index] = chunk.bytes;
    this.received++;
    this.maxIndex = Math.max(this.maxIndex, chunk.index);
    this.lastChunkAt = nowMs;
    return true;
  }

  isComplete() {
    return this.photoId !== 0 && this.received === this.total;
  }

  missing(stalled, maxCount) {
    if (!this.photoId || this.isComplete()) return [];
    const end = stalled ? this.total : this.maxIndex;
    const list = [];
    for (let i = 0; i < end && list.length < maxCount; i++) {
      if (this.chunks[i] === null) list.push(i);
    }
    return list;
  }

  toBytes() {
    if (!this.isComplete()) return null;
    const size = this.chunks.reduce((total, chunk) => total + chunk.length, 0);
    const out = new Uint8Array(size);
    let offset = 0;
    for (const chunk of this.chunks) {
      out.set(chunk, offset);
      offset += chunk.length;
    }
    return out;
  }
}

if (typeof module !== 'undefined') {
  module.exports = { xorChecksum, addChecksum, parseLine, buildCommand, PhotoAssembler };
}
