
/*
 * parser.js
 * AER 817 - Wildfire Detection Drone
 *
 * Handles:
 *   T packets: telemetry (text)
 *   P packets: photo chunks (binary JPEG)
 *
 * Telemetry format:
 *   T,seq,threshold,alert,maxTemp,gpsFix,lat,lon,sats,
 *   uptime,reqAck,hw,grid*XX\n
 *
 * Binary photo format:
 *   P,photoId,index,total,length,<raw JPEG bytes>*XX\n
 *
 * Checksum:
 *   XOR of all header bytes AND JPEG payload bytes.
 *
 * IMPORTANT:
 *   Incoming serial data must be passed as Uint8Array
 *   to PacketParser.feed(), NOT decoded as text first.
 */

// ---------------------------------------------------------------------------
// CHECKSUM HELPERS
// ---------------------------------------------------------------------------

function xorChecksum(text) {
  let c = 0;

  for (let i = 0; i < text.length; i++) {
    c ^= text.charCodeAt(i);
  }

  return c;
}

function hex2(n) {
  return n.toString(16).toUpperCase().padStart(2, '0');
}

// Used for outgoing groundstation commands
function addChecksum(body) {
  return body + '*' + hex2(xorChecksum(body));
}

// ---------------------------------------------------------------------------
// TEXT LINE PARSER
// Used for telemetry packets and other text packets
// ---------------------------------------------------------------------------

function parseLine(raw) {
  const line = raw.trim();

  const star = line.lastIndexOf('*');

  if (star < 0) {
    return { ok: false, error: 'no checksum' };
  }

  const body = line.slice(0, star);
  const givenText = line.slice(star + 1);

  if (!/^[0-9A-Fa-f]{2}$/.test(givenText)) {
    return { ok: false, error: 'bad checksum field' };
  }

  if (parseInt(givenText, 16) !== xorChecksum(body)) {
    return { ok: false, error: 'checksum mismatch' };
  }

  const f = body.split(',');

  switch (f[0]) {
    case 'T':
      return parseTelemetry(f);

    default:
      return {
        ok: false,
        error: 'unknown line type "' + f[0] + '"'
      };
  }
}

// ---------------------------------------------------------------------------
// TELEMETRY PARSER
// T,seq,threshold,alert,maxTemp,gpsFix,lat,lon,sats,
// uptime,reqAck,hw,grid
// ---------------------------------------------------------------------------

function parseTelemetry(f) {
  if (f.length !== 13) {
    return {
      ok: false,
      error: 'telemetry: expected 13 fields, got ' + f.length
    };
  }

  const gridHex = f[12];

  if (!/^[0-9A-Fa-f]{128}$/.test(gridHex)) {
    return {
      ok: false,
      error: 'telemetry: bad thermal grid'
    };
  }

  // 64 temperatures in degrees C
  const grid = [];

  for (let i = 0; i < 64; i++) {
    grid.push(parseInt(gridHex.substr(i * 2, 2), 16) / 2);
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

// ---------------------------------------------------------------------------
// OUTGOING COMMAND TO DRONE
// C,threshold,photoReq,photoId,idx;idx;idx
// ---------------------------------------------------------------------------

function buildCommand(threshold, photoReq, photoId, missingIndexes) {
  const body =
    'C,' +
    Number(threshold).toFixed(1) + ',' +
    photoReq + ',' +
    photoId + ',' +
    missingIndexes.join(';');

  return addChecksum(body) + '\n';
}

// ---------------------------------------------------------------------------
// BINARY SERIAL PACKET PARSER
//
// Handles both telemetry and binary JPEG packets.
//
// Feed incoming Web Serial Uint8Array data into:
//
//   packetParser.feed(value)
//
// Returns an array of parsed packet objects.
// ---------------------------------------------------------------------------

class PacketParser {

  constructor() {
    this.buffer = [];
    this.maxBufferSize = 100000;
  }

  feed(data) {

    // Append incoming bytes
    for (const byte of data) {
      this.buffer.push(byte);
    }

    const results = [];

    while (this.buffer.length > 0) {

      // ===========================================================
      // PHOTO PACKET
      //
      // P,photoId,index,total,length,<binary JPEG>*XX\n
      // ===========================================================

      if (this.buffer[0] === 80) { // ASCII P

        const commas = [];

        // Find the five header commas
        for (let i = 0; i < this.buffer.length; i++) {

          if (this.buffer[i] === 44) {
            commas.push(i);

            if (commas.length === 5) {
              break;
            }
          }

          // Prevent an invalid header from growing forever
          if (i > 100) {
            this.buffer.shift();
            break;
          }
        }

        if (commas.length < 5) {
          break;
        }

        const headerEnd = commas[4] + 1;

        const headerBytes = this.buffer.slice(0, headerEnd);

        const headerText = String.fromCharCode(...headerBytes);

        const fields = headerText.slice(0, -1).split(',');

        const photoId = Number(fields[1]);
        const index = Number(fields[2]);
        const total = Number(fields[3]);
        const length = Number(fields[4]);

        // Validate header fields
        if (
          !Number.isInteger(photoId) ||
          photoId <= 0 ||

          !Number.isInteger(index) ||
          index < 0 ||

          !Number.isInteger(total) ||
          total <= 0 ||
          total > 2000 ||

          index >= total ||

          !Number.isInteger(length) ||
          length <= 0 ||
          length > 150
        ) {
          this.buffer.shift();
          continue;
        }

        // Header + binary payload + checksum footer
        const packetLength = headerEnd + length + 4;

        // Wait for the complete packet
        if (this.buffer.length < packetLength) {
          break;
        }

        const payload = this.buffer.slice(
          headerEnd,
          headerEnd + length
        );

        const footer = this.buffer.slice(
          headerEnd + length,
          packetLength
        );

        // Footer must be *XX\n
        if (
          footer[0] !== 42 ||
          footer[3] !== 10
        ) {
          this.buffer.shift();
          continue;
        }

        const checksumText = String.fromCharCode(
          footer[1],
          footer[2]
        );

        if (!/^[0-9A-Fa-f]{2}$/.test(checksumText)) {
          this.buffer.shift();
          continue;
        }

        // Calculate XOR checksum over header and binary JPEG data
        let checksum = 0;

        for (const b of headerBytes) {
          checksum ^= b;
        }

        for (const b of payload) {
          checksum ^= b;
        }

        // Checksum validation
        if (checksum !== parseInt(checksumText, 16)) {

          results.push({
            ok: false,
            error: 'photo chunk: checksum mismatch',
            photoId: photoId,
            index: index
          });

          this.buffer.splice(0, packetLength);
          continue;
        }

        // Valid photo chunk
        results.push({
          ok: true,
          type: 'photoChunk',
          photoId: photoId,
          index: index,
          total: total,
          bytes: new Uint8Array(payload)
        });

        // Remove processed packet
        this.buffer.splice(0, packetLength);

      } else {

        // =========================================================
        // TELEMETRY PACKET
        //
        // T,...*XX\n
        // =========================================================

        const newline = this.buffer.indexOf(10);

        if (newline < 0) {
          break;
        }

        const lineBytes = this.buffer.splice(
          0,
          newline + 1
        );

        const line = new TextDecoder().decode(
          new Uint8Array(lineBytes)
        );

        const result = parseLine(line);

        results.push(result);
      }
    }

    // Prevent runaway memory usage if malformed data is received
    if (this.buffer.length > this.maxBufferSize) {
      this.buffer = [];
      results.push({
        ok: false,
        error: 'serial buffer overflow; buffer cleared'
      });
    }

    return results;
  }

  reset() {
    this.buffer = [];
  }
}

// ---------------------------------------------------------------------------
// PHOTO ASSEMBLER
// Collects binary chunks and reconstructs the original JPEG.
// ---------------------------------------------------------------------------

class PhotoAssembler {

  constructor() {
    this.photoId = 0;
    this.total = 0;
    this.chunks = [];
    this.received = 0;
    this.maxIndex = -1;
    this.lastChunkAt = 0;
  }

  addChunk(c, nowMs) {

    // New photo: reset assembler
    if (
      c.photoId !== this.photoId ||
      c.total !== this.total
    ) {
      this.photoId = c.photoId;
      this.total = c.total;

      this.chunks = new Array(c.total).fill(null);

      this.received = 0;
      this.maxIndex = -1;
    }

    // Ignore duplicate chunks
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

  // Return indexes of missing chunks
  missing(stalled, maxCount) {

    if (
      this.photoId === 0 ||
      this.isComplete()
    ) {
      return [];
    }

    const upTo = stalled
      ? this.total
      : this.maxIndex;

    const list = [];

    for (
      let i = 0;
      i < upTo && list.length < maxCount;
      i++
    ) {
      if (this.chunks[i] === null) {
        list.push(i);
      }
    }

    return list;
  }

  // Reconstruct original JPEG bytes
  toBytes() {

    if (!this.isComplete()) {
      throw new Error('Photo is not complete');
    }

    let size = 0;

    for (const c of this.chunks) {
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

  reset() {
    this.photoId = 0;
    this.total = 0;
    this.chunks = [];
    this.received = 0;
    this.maxIndex = -1;
    this.lastChunkAt = 0;
  }
}

// ---------------------------------------------------------------------------
// NODE.JS EXPORTS
// ---------------------------------------------------------------------------

if (typeof module !== 'undefined') {
  module.exports = {
    xorChecksum,
    addChecksum,
    parseLine,
    parseTelemetry,
    buildCommand,
    PacketParser,
    PhotoAssembler
  };
}
