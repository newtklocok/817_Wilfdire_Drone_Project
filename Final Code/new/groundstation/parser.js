// parser.js - checksummed protocol parser for the AER817 ground station.
// Wire format: BODY*XX\n, where XX is XOR of the BODY bytes.

function xorChecksum(text) {
  let c = 0;
  for (let i = 0; i < text.length; i++) {
    c ^= text.charCodeAt(i) & 0xff;
  }
  return c;
}

function hex2(n) {
  return n.toString(16).toUpperCase().padStart(2, '0');
}

function addChecksum(body) {
  return body + '*' + hex2(xorChecksum(body));
}

// -----------------------------------------------------------------------------
// Main parser
// -----------------------------------------------------------------------------

function parseLine(raw) {
  const line = String(raw).trim();
  const star = line.lastIndexOf('*');

  if (star < 0) {
    return { ok: false, error: 'no checksum' };
  }

  const body = line.slice(0, star);
  const check = line.slice(star + 1);

  if (!/^[0-9A-Fa-f]{2}$/.test(check)) {
    return { ok: false, error: 'bad checksum field' };
  }

  if (parseInt(check, 16) !== xorChecksum(body)) {
    return { ok: false, error: 'checksum mismatch' };
  }

  const f = body.split(',');

  switch (f[0]) {
    case 'T':
      return parseTelemetry(f);

    case 'P':
      return parsePhotoChunk(f);

    case 'B':
      return parsePhotoStart(f);

    case 'E':
      return parsePhotoEnd(f);

    default:
      return {
        ok: false,
        error: 'unknown line type "' + f[0] + '"'
      };
  }
}

// -----------------------------------------------------------------------------
// Telemetry
// Format:
// T,seq,threshold,alert,maxTemp,gpsFix,lat,lon,sats,uptime,reqAck,hw,grid
// -----------------------------------------------------------------------------

function parseTelemetry(f) {
  if (f.length !== 13) {
    return {
      ok: false,
      error: 'telemetry: expected 13 fields, got ' + f.length
    };
  }

  if (!/^[0-9A-Fa-f]{128}$/.test(f[12])) {
    return {
      ok: false,
      error: 'telemetry: bad thermal grid'
    };
  }

  const grid = [];

  for (let i = 0; i < 64; i++) {
    grid.push(
      parseInt(f[12].substr(i * 2, 2), 16) / 2
    );
  }

  const hw = parseInt(f[11], 10);

  return {
    ok: true,
    type: 'telemetry',

    seq: parseInt(f[1], 10),
    threshold: parseFloat(f[2]),
    alert: f[3] === '1',
    maxTemp: parseFloat(f[4]),

    gpsFix: f[5] === '1',
    lat: parseFloat(f[6]),
    lon: parseFloat(f[7]),
    sats: parseInt(f[8], 10),

    uptime: parseInt(f[9], 10),
    reqAck: parseInt(f[10], 10),

    hw: {
      thermal: !!(hw & 1),
      camera: !!(hw & 2),
      sd: !!(hw & 4)
    },

    grid: grid
  };
}

// -----------------------------------------------------------------------------
// Photo start
// Format:
// B,photoId,totalChunks,fileLength
// -----------------------------------------------------------------------------

function parsePhotoStart(f) {
  if (f.length !== 4) {
    return {
      ok: false,
      error: 'photo start: expected 4 fields'
    };
  }

  const photoId = Number(f[1]);
  const total = Number(f[2]);
  const length = Number(f[3]);

  if (
    !Number.isInteger(photoId) ||
    photoId <= 0 ||
    !Number.isInteger(total) ||
    total <= 0 ||
    total > 2000 ||
    !Number.isInteger(length) ||
    length <= 0
  ) {
    return {
      ok: false,
      error: 'photo start: invalid metadata'
    };
  }

  return {
    ok: true,
    type: 'photoStart',
    photoId,
    total,
    length
  };
}

// -----------------------------------------------------------------------------
// Photo end
// Format:
// E,photoId,totalChunks
// -----------------------------------------------------------------------------

function parsePhotoEnd(f) {
  if (f.length !== 3) {
    return {
      ok: false,
      error: 'photo end: expected 3 fields'
    };
  }

  const photoId = Number(f[1]);
  const total = Number(f[2]);

  if (
    !Number.isInteger(photoId) ||
    photoId <= 0 ||
    !Number.isInteger(total) ||
    total <= 0 ||
    total > 2000
  ) {
    return {
      ok: false,
      error: 'photo end: invalid metadata'
    };
  }

  return {
    ok: true,
    type: 'photoEnd',
    photoId,
    total
  };
}

// -----------------------------------------------------------------------------
// Photo chunk
// Format:
// P,photoId,chunkIndex,chunkTotal,base64
// -----------------------------------------------------------------------------

function parsePhotoChunk(f) {
  if (f.length !== 5) {
    return {
      ok: false,
      error: 'photo chunk: expected 5 fields, got ' + f.length
    };
  }

  const photoId = Number(f[1]);
  const index = Number(f[2]);
  const total = Number(f[3]);

  if (
    !Number.isInteger(photoId) ||
    photoId <= 0 ||
    !Number.isInteger(total) ||
    total <= 0 ||
    total > 2000 ||
    !Number.isInteger(index) ||
    index < 0 ||
    index >= total
  ) {
    return {
      ok: false,
      error: 'photo chunk: bad numbers'
    };
  }

  let bytes;

  try {
    const bin = atob(f[4]);

    bytes = new Uint8Array(bin.length);

    for (let i = 0; i < bin.length; i++) {
      bytes[i] = bin.charCodeAt(i);
    }
  } catch (_) {
    return {
      ok: false,
      error: 'photo chunk: bad base64'
    };
  }

  return {
    ok: true,
    type: 'photoChunk',
    photoId,
    index,
    total,
    bytes
  };
}

// -----------------------------------------------------------------------------
// Command to drone
// Format:
// C,threshold,photoReq,photoId,missingIndex;missingIndex;...
// -----------------------------------------------------------------------------

function buildCommand(
  threshold,
  photoReq,
  photoId,
  missingIndexes
) {
  const list = Array.isArray(missingIndexes)
    ? missingIndexes.join(';')
    : '';

  const body =
    'C,' +
    Number(threshold).toFixed(1) +
    ',' +
    Number(photoReq) +
    ',' +
    Number(photoId) +
    ',' +
    list;

  return addChecksum(body) + '\n';
}

// -----------------------------------------------------------------------------
// PhotoAssembler
// Collects chunks and reconstructs the JPEG.
// -----------------------------------------------------------------------------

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

  begin(photoId, total) {
    if (
      this.photoId !== photoId ||
      this.total !== total
    ) {
      this.photoId = photoId;
      this.total = total;

      this.chunks = new Array(total).fill(null);

      this.received = 0;
      this.maxIndex = -1;
    }
  }

  addChunk(c, nowMs) {
    this.begin(c.photoId, c.total);

    if (this.chunks[c.index] === null) {
      this.chunks[c.index] = c.bytes;
      this.received++;
    }

    if (c.index > this.maxIndex) {
      this.maxIndex = c.index;
    }

    this.lastChunkAt = nowMs;
  }

  isComplete() {
    return (
      this.photoId !== 0 &&
      this.received === this.total
    );
  }

  missing(_stalled, maxCount) {
    if (
      !this.photoId ||
      this.isComplete()
    ) {
      return [];
    }

    const list = [];

    // Check every index, including the final chunk.
    for (
      let i = 0;
      i < this.total && list.length < maxCount;
      i++
    ) {
      if (this.chunks[i] === null) {
        list.push(i);
      }
    }

    return list;
  }

  toBytes() {
    let size = 0;

    for (const c of this.chunks) {
      if (!c) {
        throw new Error('photo has missing chunks');
      }

      size += c.length;
    }

    const out = new Uint8Array(size);

    let pos = 0;

    for (const c of this.chunks) {
      out.set(c, pos);
      pos += c.length;
    }

    return out;
  }
}

// -----------------------------------------------------------------------------
// Node.js export for testing
// -----------------------------------------------------------------------------

if (typeof module !== 'undefined') {
  module.exports = {
    xorChecksum,
    addChecksum,
    parseLine,
    buildCommand,
    PhotoAssembler
  };
}