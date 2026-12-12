#ifndef SIMDJSON_SRC_GENERIC_JSLEX_JS_CHARACTER_BLOCK_H

#ifndef SIMDJSON_CONDITIONAL_INCLUDE
#define SIMDJSON_SRC_GENERIC_JSLEX_JS_CHARACTER_BLOCK_H
#include <generic/jslex/base.h>
#endif // SIMDJSON_CONDITIONAL_INCLUDE

namespace simdjson {
namespace SIMDJSON_IMPLEMENTATION {
namespace {

// The JavaScript counterpart of json_character_block.
//
// WHY THIS IS A DIFFERENT SHAPE FROM THE JSON ONE, which is the whole reason
// simdjson's stage 1 cannot simply be pointed at JavaScript:
//
// simdjson finds strings with ONE carry-less multiply -
//
//     in_string = prefix_xor(quote) ^ prev_in_string
//
// - and that is correct only because JSON has exactly ONE string delimiter.
// JavaScript has three that do NOT interchange (the apostrophe in "it's" must
// not open a string), plus three more region kinds that interleave with them:
// line comments, block comments and regex literals. "http://x" contains // and
// /[/]/ contains a delimiter. Knowing WHICH delimiter opened a region is what
// decides which one closes it, and no prefix-xor can carry that.
//
// So this block does not try to resolve regions. It emits the CANDIDATES - the
// bytes at which a region could possibly begin or end - and the serial resolver
// walks only those, with tzcnt/blsr. Measured over 25 MB of real JavaScript
// (p5, Phaser and Babylon bundles, the four API probes, ctjs's v8diff corpus):
//
//     every candidate byte      6.48%   of bytes   ->  15x fewer iterations
//     region OPENERS in code    1.05%   of bytes   ->  95x fewer iterations
//
// which is what makes a serial walk affordable. Newlines are 3.38% of that
// full mask and only matter INSIDE a line comment; `*` only inside a block
// comment. The resolver therefore consults masks by region rather than OR-ing
// them all together, and the common case is the 1% number rather than the 6%.
struct js_character_block {
  static simdjson_inline js_character_block classify(const simd::simd8x64<uint8_t>& in);

  //
  // Region delimiters.
  //
  /** Single quotes. Not necessarily string delimiters - one inside "..." is an apostrophe. */
  simdjson_inline uint64_t single_quote() const noexcept { return _single_quote; }
  /** Double quotes, with the same caveat. */
  simdjson_inline uint64_t double_quote() const noexcept { return _double_quote; }
  /** Backticks, which open a template literal. */
  simdjson_inline uint64_t backtick() const noexcept { return _backtick; }
  /** Forward slashes: division, a line comment, a block comment, or a regex. */
  simdjson_inline uint64_t slash() const noexcept { return _slash; }
  /** Asterisks, needed only to close a block comment. */
  simdjson_inline uint64_t star() const noexcept { return _star; }
  /** LF and CR, needed only to close a line comment (and for ASI, if it is ever wanted). */
  simdjson_inline uint64_t line_end() const noexcept { return _line_end; }
  /** Backslashes. Feed these to json_escape_scanner, which works UNCHANGED for JS. */
  simdjson_inline uint64_t backslash() const noexcept { return _backslash; }
  /** Dollar signs, half of a `${` template substitution hook. */
  simdjson_inline uint64_t dollar() const noexcept { return _dollar; }
  /** Open braces: the other half of `${`, and a brace-depth push. */
  simdjson_inline uint64_t brace_open() const noexcept { return _brace_open; }
  /** Close braces: a brace-depth pop, which may end a template substitution. */
  simdjson_inline uint64_t brace_close() const noexcept { return _brace_close; }

  //
  // Token shape, consulted only once a run is known to be code.
  //
  /** JavaScript whitespace: space, TAB, LF, VT, FF, CR. */
  simdjson_inline uint64_t whitespace() const noexcept { return _whitespace; }
  /**
   * Identifier characters: [A-Za-z0-9_$] and every byte > 127.
   *
   * Treating ALL non-ASCII as an identifier character is deliberately what
   * ctjs does (vparse.hpp:41) rather than real ID_Start/ID_Continue. p5.js has
   * Greek identifiers, and the differential test requires the two lexers to
   * agree EXACTLY - so implementing the standard properly here would show up
   * as a failure, not an improvement.
   */
  simdjson_inline uint64_t id_part() const noexcept { return _id_part; }
  /**
   * Anything that is neither an identifier character nor whitespace starts a
   * punctuator. Derived by negation, the way json_character_block gets
   * scalar(); like that one, it sets bits past the end of a partial block and
   * the caller is expected to bound it.
   */
  simdjson_inline uint64_t op() const noexcept { return ~(_id_part | _whitespace); }

  /**
   * Where a lexical region can OPEN while we are in code. This is the mask the
   * resolver walks in the common case, and the 1.05% measured above.
   */
  simdjson_inline uint64_t region_open() const noexcept {
    return _single_quote | _double_quote | _backtick | _slash;
  }

  uint64_t _single_quote;
  uint64_t _double_quote;
  uint64_t _backtick;
  uint64_t _slash;
  uint64_t _star;
  uint64_t _line_end;
  uint64_t _backslash;
  uint64_t _dollar;
  uint64_t _brace_open;
  uint64_t _brace_close;
  uint64_t _whitespace;
  uint64_t _id_part;
};

} // unnamed namespace
} // namespace SIMDJSON_IMPLEMENTATION
} // namespace simdjson

#endif // SIMDJSON_SRC_GENERIC_JSLEX_JS_CHARACTER_BLOCK_H
