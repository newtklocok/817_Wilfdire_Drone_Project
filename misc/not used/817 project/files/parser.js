const PHOTO_CHUNK_BYTES = 150;  // Matches drone_onboard.ino
const MAX_PHOTO_CHUNKS = 2000;

function xorChecksum(text) {
  let c = 0;
  for (let i = 0; i < text.length; i++) c ^= text.charCodeAt(i);
  return c;
}

function hex2(n) {
  return n.toString(16).toUpperCase().padStart(2, '0');
}

function addChecksum(body) {
  return body + '*' + hex2(xorChecksum(body));
}

function parseLine(raw) {
  const line = raw.trim();
  const star = line.lastIndexOf('*');
  if (star < 0) return { ok: false, error: 'no checksum' };

  const body = line.slice(0, star);
  const givenText = line.slice(star + 1);
  if (!/^[0-9A-Fa-f]{2}$/.test(givenText)) {
    return { ok: false, error: 'bad checksum field' };
  }
  if (parseInt(givenText, 16) !== xorChecksum(body)) {
    return { ok: false, error: 'checksum mismatch' };
  }

  const fields = body.split(',');
  switch (fields[0]) {
    case 'T': return parseTelemetry(fields);
    case 'P': return parsePhotoChunk(fields);
    case 'S': return parsePhotoMarker(fields, 'photoStart', 4);
    case 'E': return parsePhotoMarker(fields, 'photoEnd', 3);
    default: return { ok: false, error: 'unknown line type "' + fields[0] + '"' };
  }
}

function parseCounter(text) {
  if (!/^[0-9]{1,10}$/.test(text)) return null;
  const n = Number(text);
  return n <= 0xFFFFFFFF ? n : null;
}

// T,seq,threshold,alert,maxTemp,gpsFix,lat,lon,sats,uptime,reqAck,hw,grid
function parseTelemetry(f) {
  if (f.length !== 13) {
    return { ok: false, error: 'telemetry: expected 13 fields, got ' + f.length };
  }

  const gridHex = f[12];
  if (!/^[0-9A-Fa-f]{128}$/.test(gridHex)) {
    return { ok: false, error: 'telemetry: bad thermal grid' };
  }

  const seq = parseCounter(f[1]);
  const uptime = parseCounter(f[9]);
  const reqAck = parseCounter(f[10]);
  if (seq === null || uptime === null || reqAck === null) {
    return { ok: false, error: 'telemetry: bad counter' };
  }

  const grid = [];
  for (let i = 0; i < 64; i++) {
    grid.push(parseInt(gridHex.substr(i * 2, 2), 16) / 2);
  }

  const hw = parseInt(f[11], 10);
  return {
    ok: true,
    type: 'telemetry',
    seq,
    threshold: parseFloat(f[2]),
    alert: f[3] === '1',
    maxTemp: parseFloat(f[4]),
    gpsFix: f[5] === '1',
    lat: parseFloat(f[6]),
    lon: parseFloat(f[7]),
    sats: parseInt(f[8], 10),
    uptime,
    reqAck,
    hw: { thermal: !!(hw & 1), camera: !!(hw & 2), sd: !!(hw & 4) },
    grid
  };
}

// P,photoId,chunkIndex,totalChunks,base64
function parsePhotoChunk(f) {
  if (f.length !== 5) {
    return { ok: false, error: 'photo chunk: expected 5 fields, got ' + f.length };
  }

  const photoId = parseCounter(f[1]);
  const index = parseCounter(f[2]);
  const total = parseCounter(f[3]);
  if (!photoId || !total || total > MAX_PHOTO_CHUNKS || index === null || index >= total) {
    return { ok: false, error: 'photo chunk: bad numbers' };
  }

  if (!/^[A-Za-z0-9+/]{2,200}={0,2}$/.test(f[4]) || f[4].length % 4 !== 0) {
    return { ok: false, error: 'photo chunk: bad base64' };
  }

  let bytes;
  try {
    const bin = atob(f[4]);
    bytes = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
  } catch {
    return { ok: false, error: 'photo chunk: bad base64' };
  }

  if (bytes.length > PHOTO_CHUNK_BYTES ||
      (index < total - 1 && bytes.length !== PHOTO_CHUNK_BYTES)) {
    return { ok: false, error: 'photo chunk: wrong byte count' };
  }

  return { ok: true, type: 'photoChunk', photoId, index, total, bytes };
}

// S,photoId,totalChunks,totalBytes or E,photoId,totalChunks
function parsePhotoMarker(f, type, fieldCount) {
  if (f.length !== fieldCount) {
    return { ok: false, error: type + ': expected ' + fieldCount + ' fields, got ' + f.length };
  }

  const photoId = parseCounter(f[1]);
  const total = parseCounter(f[2]);
  if (!photoId || !total || total > MAX_PHOTO_CHUNKS) {
    return { ok: false, error: type + ': bad numbers' };
  }

  if (type === 'photoStart') {
    const totalBytes = parseCounter(f[3]);
    if (totalBytes < 4 || Math.ceil(totalBytes / PHOTO_CHUNK_BYTES) !== total) {
      return { ok: false, error: 'photo start: wrong total byte count' };
    }
    return { ok: true, type, photoId, total, totalBytes };
  }

  return { ok: true, type, photoId, total };
}

function buildCommand(threshold, photoReq, photoId, missingIndexes) {
  const body = 'C,' + Number(threshold).toFixed(1) + ',' + photoReq + ',' +
    photoId + ',' + missingIndexes.join(';');
  return addChecksum(body) + '\n';
}

class PhotoAssembler {
  constructor() {
    this.reset();
  }

  reset() {
    this.photoId = 0;
    this.total = 0;
    this.totalBytes = null;
    this.chunks = [];
    this.received = 0;
  }

  // P and E can start a photo if its S marker was lost.
  start(photoId, total, totalBytes = null) {
    if (photoId !== this.photoId) {
      this.photoId = photoId;
      this.total = total;
      this.totalBytes = null;
      this.chunks = new Array(total).fill(null);
      this.received = 0;
    }

    if (total !== this.total) return false;

    if (totalBytes !== null) {
      if (this.totalBytes !== null && totalBytes !== this.totalBytes) return false;
      this.totalBytes = totalBytes;
      const last = this.chunks[total - 1];
      if (last && last.length !== this.lastChunkSize()) {
        this.chunks[total - 1] = null;
        this.received--;
      }
    }
    return true;
  }

  lastChunkSize() {
    return this.totalBytes - (this.total - 1) * PHOTO_CHUNK_BYTES;
  }

  addChunk(c) {
    if (!this.start(c.photoId, c.total)) return false;
    if (c.index === this.total - 1 && this.totalBytes !== null &&
        c.bytes.length !== this.lastChunkSize()) {
      return false;
    }

    if (this.chunks[c.index] === null) {
      this.chunks[c.index] = c.bytes;
      this.received++;
    }
    return true;
  }

  isComplete() {
    return this.photoId !== 0 && this.received === this.total;
  }

  missing(maxCount) {
    const list = [];
    if (this.photoId === 0) return list;
    for (let i = 0; i < this.total && list.length < maxCount; i++) {
      if (this.chunks[i] === null) list.push(i);
    }
    return list;
  }

  // Call once all chunks are present.
  toBytes() {
    let size = 0;
    for (const chunk of this.chunks) size += chunk.length;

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