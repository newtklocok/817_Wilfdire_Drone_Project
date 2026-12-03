/*
  parser.js - turns the raw text lines coming from the LoRa link into plain JS objects.
  Used by groundstation.html (keep both files in the same folder).

  Line format (see the header of drone_onboard.ino for the full description):
      <body>*<XX>\n          XX = XOR of all characters of <body>, as 2 hex digits

  Bodies we understand:
      T,seq,threshold,alert,maxTemp,gpsFix,lat,lon,sats,uptime,reqAck,hw,grid   (telemetry)
      S,photoId,totalChunks,totalBytes                                          (photo sending: starts)
      P,photoId,chunkIndex,chunkTotal,base64                                    (photo chunk)
      E,photoId,totalChunks                                                     (photo: end of round, drone waits for our answer)

  parseLine() always returns an object with  ok: true/false.
  If ok is false there is an  error  string explaining why.
*/

// ---------------------------------------------------------------------------
// Checksum helpers (same maths as the Arduino code)
// ---------------------------------------------------------------------------
function xorChecksum(text) {
  let c = 0;
  for (let i = 0; i < text.length; i++) c ^= text.charCodeAt(i);
  return c;
}

function hex2(n) {
  return n.toString(16).toUpperCase().padStart(2, '0');
}

// "C,40.0,1,0," -> "C,40.0,1,0,*3A"
function addChecksum(body) {
  return body + '*' + hex2(xorChecksum(body));
}

// ---------------------------------------------------------------------------
// Main entry: one received line -> object
// ---------------------------------------------------------------------------
function parseLine(raw) {
  const line = raw.trim();
  const star = line.lastIndexOf('*');
  if (star < 0) return { ok: false, error: 'no checksum' };

  const body = line.slice(0, star);
  const givenText = line.slice(star + 1);
  if (!/^[0-9A-Fa-f]{2}$/.test(givenText)) return { ok: false, error: 'bad checksum field' };
  if (parseInt(givenText, 16) !== xorChecksum(body)) return { ok: false, error: 'checksum mismatch' };

  const f = body.split(',');
  switch (f[0]) {
    case 'T': return parseTelemetry(f);
    case 'P': return parsePhotoChunk(f);
    case 'S': return parsePhotoMarker(f, 'photoStart', 4);
    case 'E': return parsePhotoMarker(f, 'photoEnd', 3);
    default:  return { ok: false, error: 'unknown line type "' + f[0] + '"' };
  }
}

// T,seq,threshold,alert,maxTemp,gpsFix,lat,lon,sats,uptime,reqAck,hw,grid
function parseTelemetry(f) {
  if (f.length !== 13) return { ok: false, error: 'telemetry: expected 13 fields, got ' + f.length };
  const gridHex = f[12];
  if (!/^[0-9A-Fa-f]{128}$/.test(gridHex)) return { ok: false, error: 'telemetry: bad thermal grid' };

  const grid = [];                                    // 64 temperatures in deg C
  for (let i = 0; i < 64; i++) {
    grid.push(parseInt(gridHex.substr(i * 2, 2), 16) / 2);   // byte = temp x 2
  }
  const hw = parseInt(f[11], 10);

  return {
    ok: true,
    type: 'telemetry',
    seq:       parseInt(f[1], 10),
    threshold: parseFloat(f[2]),
    alert:     f[3] === '1',
    maxTemp:   parseFloat(f[4]),
    gpsFix:    f[5] === '1',
    lat:       parseFloat(f[6]),
    lon:       parseFloat(f[7]),
    sats:      parseInt(f[8], 10),
    uptime:    parseInt(f[9], 10),                    // seconds
    reqAck:    parseInt(f[10], 10),
    hw: { thermal: !!(hw & 1), camera: !!(hw & 2), sd: !!(hw & 4) },
    grid: grid                                        // row-major: grid[row * 8 + col]
  };
}

// P,photoId,chunkIndex,chunkTotal,base64
function parsePhotoChunk(f) {
  if (f.length !== 5) return { ok: false, error: 'photo chunk: expected 5 fields, got ' + f.length };
  const photoId = parseInt(f[1], 10);
  const index   = parseInt(f[2], 10);
  const total   = parseInt(f[3], 10);
  if (!(photoId > 0) || !(total > 0) || total > 2000 || !(index >= 0) || index >= total) {
    return { ok: false, error: 'photo chunk: bad numbers' };
  }
  let bytes;
  try {
    const bin = atob(f[4]);
    bytes = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
  } catch (e) {
    return { ok: false, error: 'photo chunk: bad base64' };
  }
  return { ok: true, type: 'photoChunk', photoId, index, total, bytes };
}

// S,photoId,totalChunks,totalBytes   or   E,photoId,totalChunks
function parsePhotoMarker(f, type, fieldCount) {
  if (f.length !== fieldCount) return { ok: false, error: type + ': expected ' + fieldCount + ' fields, got ' + f.length };
  const photoId = parseInt(f[1], 10);
  const total   = parseInt(f[2], 10);
  if (!(photoId > 0) || !(total > 0) || total > 2000) return { ok: false, error: type + ': bad numbers' };
  return { ok: true, type, photoId, total };
}

// ---------------------------------------------------------------------------
// Command for the drone:  C,threshold,photoReq,photoId,idx;idx;idx
// ---------------------------------------------------------------------------
function buildCommand(threshold, photoReq, photoId, missingIndexes) {
  const body = 'C,' + Number(threshold).toFixed(1) + ',' + photoReq + ',' + photoId + ',' + missingIndexes.join(';');
  return addChecksum(body) + '\n';
}

// ---------------------------------------------------------------------------
// PhotoAssembler - collects chunks until the whole JPEG has arrived
// ---------------------------------------------------------------------------
class PhotoAssembler {
  constructor() {
    this.photoId = 0;       // 0 = nothing received yet
    this.total = 0;
    this.chunks = [];
    this.received = 0;
  }

  // Call when we learn about a photo (S, P or E line). A different photoId = new photo -> start over.
  start(photoId, total) {
    if (photoId !== this.photoId || total !== this.total) {
      this.photoId = photoId;
      this.total = total;
      this.chunks = new Array(total).fill(null);
      this.received = 0;
    }
  }

  addChunk(c) {
    this.start(c.photoId, c.total);
    if (this.chunks[c.index] === null) {      // duplicates (resends) are simply ignored
      this.chunks[c.index] = c.bytes;
      this.received++;
    }
  }

  isComplete() {
    return this.photoId !== 0 && this.received === this.total;
  }

  // Indexes of the chunks we do not have yet (at most maxCount of them)
  missing(maxCount) {
    const list = [];
    if (this.photoId === 0) return list;
    for (let i = 0; i < this.total && list.length < maxCount; i++) {
      if (this.chunks[i] === null) list.push(i);
    }
    return list;
  }

  // Joins all chunks into one Uint8Array (the JPEG file). Only call when complete.
  toBytes() {
    let size = 0;
    for (const c of this.chunks) size += c.length;
    const out = new Uint8Array(size);
    let pos = 0;
    for (const c of this.chunks) { out.set(c, pos); pos += c.length; }
    return out;
  }
}

// Lets the Node test script load this file; the browser ignores this.
if (typeof module !== 'undefined') {
  module.exports = { xorChecksum, addChecksum, parseLine, buildCommand, PhotoAssembler };
}
