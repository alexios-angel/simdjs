#ifndef SIMDJSON_JSLEX_H
#define SIMDJSON_JSLEX_H

#include "simdjson/base.h"
#include "simdjson/error.h"

#include <cstdint>
#include <vector>

// A JavaScript lexer built on simdjson's block machinery.
//
// This is NOT a JSON parser with more characters bolted on. simdjson finds
// strings with one carry-less multiply - prefix_xor(quote) - which is correct
// only because JSON has exactly ONE string delimiter. JavaScript has three that
// do not interchange, plus line comments, block comments and regex literals,
// all of which interleave: "http://x" has // inside a string and /[/]/ has a
// delimiter inside a regex. Knowing WHICH delimiter opened a region is what
// decides which closes it, and no prefix-xor carries that.
//
// What IS reused is everything around that: the block reader, the
// multi-architecture dispatch, the tzcnt/blsr bit loop, and the UTF-8
// validator. The SIMD layer produces candidate masks; a serial state machine
// walks only the set bits. Measured over 25 MB of real JavaScript (p5, Phaser
// and Babylon bundles), region openers are 1.05% of bytes, so that walk costs
// roughly a 95th of a byte-at-a-time scan.
//
// THIS LEXER TARGETS ECMASCRIPT, NOT ctjs's LEXER. ctjs is deliberately loose
// in several places - it emits a template literal as one token with ${} kept
// inside, treats `)` as always-division and `}` as always-regex, and lexes
// 1.2.3 as a single number. Those are not reproduced here. The consequence is
// that the ctjs differential test is no longer an identity check, so
// tools/jslex-diff applies a normalising transform and then requires every
// residual difference to fall into a NAMED expected category. An unclassified
// difference is a failure, not a note.

namespace simdjson {
namespace jslex {

/** What a token is. */
enum class token_kind : uint16_t {
  /** End of input. Always the last token; its length is zero. */
  end = 0,
  /** An identifier. Any byte > 127 counts as an identifier character. */
  identifier,
  /** A private class field, `#count`. The `#` is part of the lexeme. */
  private_name,
  /** A reserved word. */
  keyword,
  /** A numeric literal. Check flag_bigint for the `n` suffix. */
  number,
  /** A string literal, quotes included in the lexeme. */
  string,
  /** A template with no substitutions: `abc` */
  template_full,
  /** The opening piece of a template: `abc${ */
  template_head,
  /** A piece between two substitutions: }abc${ */
  template_middle,
  /** The closing piece: }abc` */
  template_tail,
  /** A regular expression literal, flags included. */
  regex,
  /** An operator or punctuator. */
  punctuator,
};

/** Extra facts about a token that do not deserve a kind of their own. */
enum token_flags : uint16_t {
  flag_none = 0,
  /** A line terminator appeared between this token and the previous one. Needed for real ASI. */
  flag_newline_before = 1u << 0,
  /** The lexeme contains at least one backslash escape, so it is not its own value. */
  flag_has_escapes = 1u << 1,
  /** The region was still open at end of input: an unterminated string, comment or template. */
  flag_unterminated = 1u << 2,
  /** A BigInt literal: the `n` suffix is present. */
  flag_bigint = 1u << 3,
  /** A legacy octal literal such as 017, which is a syntax error in strict mode. */
  flag_legacy_octal = 1u << 4,
};

/**
 * One token. TWELVE bytes - 32 + 32 + 16 + 16 bits.
 *
 * The length is a full 32 bits ON PURPOSE. A packed 64-bit record with a 16-bit
 * length caps a token at 65535 bytes, and real bundles routinely carry a single
 * string literal past that - an inlined data: URI or an embedded source map.
 * p5.js is 4.5 MB; silently truncating one of its literals would be a very
 * quiet bug.
 *
 * Twelve rather than a padded sixteen: p5.js lexes to roughly 450,000 tokens,
 * so the difference is 5.4 MB against 7.2 MB, and a 12-byte stride costs an
 * integer multiply on indexing that no measurement has ever noticed.
 */
struct token {
  /** Byte offset of the first character of the lexeme. */
  uint32_t offset;
  /** Length of the lexeme in bytes. */
  uint32_t length;
  /** What it is. */
  token_kind kind;
  /** A bitwise OR of token_flags. */
  uint16_t flags;
};

static_assert(sizeof(token) == 12, "token is meant to be exactly 12 bytes");

/** What the lexer had to skip, so a caller can tell silence from cleanliness. */
struct report {
  /** How many input bytes matched no rule and were skipped. */
  uint32_t skipped = 0;
  /** Offset of the first such byte, meaningful only when skipped > 0. */
  uint32_t first_skip = 0;
  /** How many regions were still open at end of input. */
  uint32_t unterminated = 0;
};

/**
 * Lex JavaScript source into a token vector.
 *
 * `source` must have at least SIMDJSON_PADDING readable bytes past its end -
 * use padded_string or padded_string_view, exactly as the JSON entry points
 * require. The tokens hold offsets into `source`, so it must outlive them.
 *
 * The lexer is TOTAL: it never fails on malformed input. A byte matching no
 * rule is skipped and counted in `out_report`; an unterminated region produces
 * a token carrying flag_unterminated. That keeps a page with one bad script
 * from taking the rest of the page down with it.
 */
simdjson_warn_unused error_code lex(const uint8_t *source, size_t len,
                                    std::vector<token> &out,
                                    report *out_report = nullptr) noexcept;

/**
 * Lex with the byte-at-a-time scanner, whatever the CPU supports.
 *
 * This is the ORACLE, and it is public so the differential harness can name it.
 * Comparing `lex` against itself proves nothing on a machine whose runtime
 * detection already picked the vectorised path, which is every machine that
 * matters - so the two implementations have to be separately reachable.
 */
simdjson_warn_unused error_code lex_scalar(const uint8_t *source, size_t len,
                                           std::vector<token> &out,
                                           report *out_report = nullptr) noexcept;

/** The name of a kind, for diagnostics and the differential harness. */
const char *kind_name(token_kind kind) noexcept;

} // namespace jslex
} // namespace simdjson

#endif // SIMDJSON_JSLEX_H
