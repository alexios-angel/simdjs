#ifndef SIMDJSON_SRC_GENERIC_JSLEX_JS_SIMD_SCANNER_H

#ifndef SIMDJSON_CONDITIONAL_INCLUDE
#define SIMDJSON_SRC_GENERIC_JSLEX_JS_SIMD_SCANNER_H
#include <generic/jslex/base.h>
#include <generic/jslex/js_character_block.h>
#endif // SIMDJSON_CONDITIONAL_INCLUDE

namespace simdjson {
namespace SIMDJSON_IMPLEMENTATION {
namespace {

//
// The SIMD scanner: the six questions scalar_scanner answers, answered a
// register at a time.
//
// THE FIRST VERSION OF THIS FILE WAS SLOWER THAN THE SCALAR ONE, and the reason
// is worth keeping written down because it is not obvious.
//
// It classified each 64-byte block ONCE, with js_character_block::classify,
// and cached the result - the shape simdjson's JSON stage 1 uses. That computes
// TWELVE masks in about 90 instructions, or ~1.4 per byte, which is already
// what a scalar scan of those bytes costs. It only wins if the twelve masks are
// reused across a long run.
//
// They are not. Measured over the corpus, JavaScript averages 8.00 bytes per
// TOKEN, so a typical identifier or whitespace run is well under one register.
// A block would be classified, one mask consulted for a handful of bytes, and
// the other eleven thrown away. The measured result was 0.91x - a regression -
// and worst on minified Babylon (0.86x) which has the shortest runs of all.
//
// So each operation below computes ONLY its own mask, and does it over 32 bytes
// rather than 64 so that a scan terminating immediately wastes half as much.
// js_character_block is left alone: it is correct, it is tested, and it is what
// a bulk stage-1-style pass would want. It is simply not what a lexer wants.
//
// STILL STATELESS between chunks - escapes are found by looking for the
// backslash rather than by a carried escape mask, so a chunk depends on nothing
// but its own bytes. Reading up to 32 bytes past `len` is safe: callers
// guarantee SIMDJSON_PADDING, as simdjson's JSON entry points require.
//
class simd_scanner {
public:
  simd_scanner(const uint8_t *buf, size_t len) noexcept : src(buf), n(len) {}

  simdjson_inline size_t skip_whitespace(size_t p, bool &saw_newline) noexcept {
    while (p < n) {
      const size_t base = chunk_of(p);
      const simd8<uint8_t> v = load(base);
      const uint32_t keep = bits_from(p, base);
      const uint32_t non_ws = (~whitespace_mask(v)) & keep;
      // Only the whitespace actually consumed counts: checking the whole chunk
      // would pick up a newline after the run had already ended.
      const uint32_t consumed = non_ws ? lowest_bit(non_ws) - 1 : ~uint32_t(0);
      if (line_end_mask(v) & consumed & keep) { saw_newline = true; }
      if (non_ws) { return clamp(base + count_trailing(non_ws)); }
      p = base + 32;
    }
    return n;
  }

  // The single most valuable one: identifiers are the most numerous token in
  // real code, so this is the scan that runs most often.
  simdjson_inline size_t skip_id_part(size_t p) noexcept {
    while (p < n) {
      const size_t base = chunk_of(p);
      const simd8<uint8_t> v = load(base);
      const uint32_t m = (~id_part_mask(v)) & bits_from(p, base);
      if (m) { return clamp(base + count_trailing(m)); }
      p = base + 32;
    }
    return n;
  }

  simdjson_inline size_t find_line_end(size_t p) noexcept {
    while (p < n) {
      const size_t base = chunk_of(p);
      const simd8<uint8_t> v = load(base);
      const uint32_t m = line_end_mask(v) & bits_from(p, base);
      if (m) { return clamp(base + count_trailing(m)); }
      p = base + 32;
    }
    return n;
  }

  simdjson_inline size_t find_string_stop(size_t p, uint8_t quote) noexcept {
    while (p < n) {
      const size_t base = chunk_of(p);
      const simd8<uint8_t> v = load(base);
      const uint32_t m = (eq(v, quote) | eq(v, '\\') | line_end_mask(v)) & bits_from(p, base);
      if (m) { return clamp(base + count_trailing(m)); }
      p = base + 32;
    }
    return n;
  }

  simdjson_inline size_t find_template_stop(size_t p) noexcept {
    while (p < n) {
      const size_t base = chunk_of(p);
      const simd8<uint8_t> v = load(base);
      const uint32_t m = (eq(v, '`') | eq(v, '\\') | eq(v, '$')) & bits_from(p, base);
      if (m) { return clamp(base + count_trailing(m)); }
      p = base + 32;
    }
    return n;
  }

  // Block comments need two answers at once: where the `*/` is, and whether a
  // line terminator came BEFORE it.
  simdjson_inline size_t find_block_comment_end(size_t p, bool &saw_newline) noexcept {
    while (p < n) {
      const size_t base = chunk_of(p);
      const simd8<uint8_t> v = load(base);
      const uint32_t keep = bits_from(p, base);
      const uint32_t ends = line_end_mask(v) & keep;
      uint32_t stars = eq(v, '*') & keep;
      while (stars) {
        const size_t at = base + count_trailing(stars);
        if (at + 1 < n && src[at + 1] == '/') {
          const uint32_t below = (uint32_t(1) << (at - base)) - 1;
          if (ends & below) { saw_newline = true; }
          return at + 2;
        }
        stars &= stars - 1;   // clear the lowest set bit
      }
      if (ends) { saw_newline = true; }
      p = base + 32;
    }
    return n;
  }

private:
  const uint8_t *src;
  size_t n;

  //
  // A SCALAR PROBE BEFORE ESCALATING WAS TRIED, AND MEASURED WORSE. Recorded
  // here so it is not tried again.
  //
  // The reasoning was sound: the corpus averages 8.00 bytes per token and
  // minified Babylon 5.70, so most runs are shorter than one register and the
  // load-and-mask setup looks like it cannot pay for itself. Scanning 16 bytes
  // scalar first should therefore have cost nothing and saved the setup.
  //
  // It did not. Callgrind, on the same three bundles (scalar/simd ratio):
  //
  //                       no probe    id+ws probe   probe everywhere
  //     p5.js               1.062x        1.057x            1.032x
  //     phaser.js              n/m        1.120x            1.098x
  //     babylon.js          0.971x        0.969x            0.946x
  //
  // Every probe made things worse, monotonically. The runs that reach these
  // scanners are evidently the LONG ones - the short ones are consumed by the
  // punctuator and number paths, which were always scalar - so the probe was
  // pure added work in front of a register that was already earning its keep.
  //
  static constexpr size_t CHUNK = sizeof(simd8<uint8_t>);
  static_assert(CHUNK == 32, "this scanner is written for a 32-byte register; "
                             "another width needs its own mask helpers");

  static simdjson_inline size_t chunk_of(size_t p) noexcept { return p & ~(CHUNK - 1); }
  static simdjson_inline uint32_t bits_from(size_t p, size_t base) noexcept {
    return ~uint32_t(0) << (p - base);
  }
  static simdjson_inline uint32_t lowest_bit(uint32_t x) noexcept { return x & (~x + 1); }
  static simdjson_inline size_t count_trailing(uint32_t x) noexcept {
    return size_t(trailing_zeroes(uint64_t(x)));
  }
  simdjson_inline size_t clamp(size_t p) const noexcept { return p < n ? p : n; }
  simdjson_inline simd8<uint8_t> load(size_t base) const noexcept {
    return simd8<uint8_t>::load(src + base);
  }

  static simdjson_inline uint32_t eq(const simd8<uint8_t> v, uint8_t c) noexcept {
    return uint32_t((v == simd8<uint8_t>::splat(c)).to_bitmask());
  }

  static simdjson_inline uint32_t line_end_mask(const simd8<uint8_t> v) noexcept {
    return eq(v, '\n') | eq(v, '\r');
  }

  // Space, TAB, LF, VT, FF, CR - two wider than JSON's set. One shuffle and one
  // compare: the low nibble picks the only byte that could match, and the
  // fillers are chosen so none of them can equal a byte carrying that nibble.
  static simdjson_inline uint32_t whitespace_mask(const simd8<uint8_t> v) noexcept {
    const simd8<uint8_t> table = simd8<uint8_t>::repeat_16(
      ' ', 100, 100, 100, 17, 100, 113, 2,
      100, '\t', '\n', '\v', '\f', '\r', 100, 100
    );
    return uint32_t((v == v.lookup_16(table)).to_bitmask());
  }

  //
  // [A-Za-z0-9_$] plus every byte > 127, in nine instructions.
  //
  // The nibble-pair set-membership test: LOW_TABLE[low nibble] is a bitmask of
  // which HIGH nibbles complete a member of the set, HIGH_TABLE[high nibble] is
  // that nibble's bit, and a byte is a member exactly when the two overlap. It
  // covers ASCII in two shuffles; the bytes above 127 are a single movemask of
  // the sign bit, which is why they cost nothing to include.
  //
  // The tables are derived, not guessed, and js_idpart_table_check verifies
  // them against all 256 byte values.
  //
  static simdjson_inline uint32_t id_part_mask(const simd8<uint8_t> v) noexcept {
    const simd8<uint8_t> low_table = simd8<uint8_t>::repeat_16(
      // lo 0: 0/P/p   1-9: digits+letters   A: J/Z/j/z   B-E: K-N/k-n   F: O/_/o
      0xA8, 0xF8, 0xF8, 0xF8, 0xFC, 0xF8, 0xF8, 0xF8,
      0xF8, 0xF8, 0xF0, 0x50, 0x50, 0x50, 0x50, 0x70
    );
    const simd8<uint8_t> high_table = simd8<uint8_t>::repeat_16(
      0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80,
      0,    0,    0,    0,    0,    0,    0,    0
    );
    const simd8<uint8_t> both = v.lookup_16(low_table) & v.shr<4>().lookup_16(high_table);
    const uint32_t ascii_id = uint32_t(both.any_bits_set().to_bitmask());
    const uint32_t non_ascii = uint32_t(v.get_bit<7>());
    return ascii_id | non_ascii;
  }
};

} // unnamed namespace
} // namespace SIMDJSON_IMPLEMENTATION
} // namespace simdjson

#endif // SIMDJSON_SRC_GENERIC_JSLEX_JS_SIMD_SCANNER_H
