#ifndef SIMDJSON_SRC_GENERIC_JSLEX_JS_LEXER_IMPL_H

// NOTE THE GUARD SHAPE. The define lives INSIDE the conditional-include test,
// which is simdjson's convention and is load-bearing rather than cosmetic: in
// the amalgamated build SIMDJSON_CONDITIONAL_INCLUDE is defined before the
// per-architecture .cpp files, so the guard is never set and this header is
// re-parsed once per architecture. That is what puts each copy of the lexer
// inside its own `#pragma GCC target` region. Defining the guard unconditionally
// - the shape a .cpp file has - parses the lexer ONCE, outside every target
// region, and then nothing AVX2 can be inlined into it.
#ifndef SIMDJSON_CONDITIONAL_INCLUDE
#define SIMDJSON_SRC_GENERIC_JSLEX_JS_LEXER_IMPL_H
#include <generic/jslex/base.h>
#include <simdjson/jslex.h>
#include <cstring>
#include <string_view>
#include <vector>
#endif // SIMDJSON_CONDITIONAL_INCLUDE

// The SCALAR reference lexer.
//
// It exists for three reasons, in order of importance:
//
//   1. It DEFINES the semantics. Every SIMD implementation is differentially
//      tested against this one, so "what should the lexer do here" has exactly
//      one answer and it is readable.
//   2. It is the `fallback` implementation. fallback.cpp has no
//      json_character_block::classify to extend - it uses its own
//      byte-at-a-time structural_scanner - so the fallback JS path was always
//      going to be a separate scalar lexer rather than another classify().
//   3. It is what runs first while the SIMD path is being built, so the
//      harness has something to check from day one.
//
// The hard part of lexing JavaScript is not speed, it is that `/` and `}` mean
// different things depending on what came before. `a / b` divides; `if (a) /b/`
// does not. `{}` closes a block, after which a regex may start; `({})` closes
// an object literal, after which one may not. Neither can be decided by looking
// at the character, and neither can be decided by a single boolean either:
// `)` is division-ish after `(a)` and regex-ish after `if (a)`. What decides it
// is a stack of syntactic contexts, which is the design acorn uses and the one
// implemented below.

namespace simdjson {
namespace SIMDJSON_IMPLEMENTATION {
namespace {
namespace jslex_impl {

// The public token vocabulary lives outside the per-architecture namespaces;
// everything below is one build of the lexer that produces it.
using ::simdjson::jslex::flag_bigint;
using ::simdjson::jslex::flag_has_escapes;
using ::simdjson::jslex::flag_legacy_octal;
using ::simdjson::jslex::flag_newline_before;
using ::simdjson::jslex::flag_none;
using ::simdjson::jslex::flag_unterminated;
using ::simdjson::jslex::report;
using ::simdjson::jslex::token;
using ::simdjson::jslex::token_kind;

//
// Character classes.
//
// EVERY BYTE > 127 IS AN IDENTIFIER CHARACTER. That is ctjs's rule
// (vparse.hpp:41) rather than the standard's ID_Start/ID_Continue, and it is
// kept deliberately: p5.js declares Greek identifiers, the engine's pages are
// UTF-8, and a "proper" Unicode implementation would reject nothing that
// matters while adding a table the size of the rest of this file.
//
constexpr bool is_id_start(uint8_t c) noexcept {
  return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '_' || c == '$' || c > 127;
}
constexpr bool is_id_part(uint8_t c) noexcept {
  return is_id_start(c) || (c >= '0' && c <= '9');
}
constexpr bool is_digit(uint8_t c) noexcept { return c >= '0' && c <= '9'; }
constexpr bool is_hex(uint8_t c) noexcept {
  return is_digit(c) || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
}
constexpr bool is_binary(uint8_t c) noexcept { return c == '0' || c == '1'; }
constexpr bool is_octal(uint8_t c) noexcept { return c >= '0' && c <= '7'; }
constexpr bool is_line_terminator(uint8_t c) noexcept { return c == '\n' || c == '\r'; }
constexpr bool is_whitespace(uint8_t c) noexcept {
  return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\v' || c == '\f';
}

//
// The reserved words.
//
// This is ctjs's list, VERBATIM (vparse.hpp:49). Which words are keywords is
// a contract with ctjs's parser - it asks `is_kw("const")` and friends by name
// - so unlike the lexing rules, there is no reason to "correct" it and every
// reason not to. `of`, `get`, `set`, `static`, `async` are contextual, and the
// parser handles that at the construct that cares.
//
constexpr std::string_view keywords[] = {
    "await", "break", "case", "catch", "class", "const", "continue", "default",
    "delete", "do", "else", "extends", "false", "finally", "for", "function",
    "if", "in", "instanceof", "let", "new", "null", "return", "super", "switch",
    "this", "throw", "true", "try", "typeof", "var", "void", "while", "with",
    "yield", "async", "of", "static", "get", "set", "import", "export"};

// The keywords that are VALUES, and so can be followed by division rather than
// by a regex. `this / 2` divides; `return /re/` does not.
constexpr bool is_value_keyword(std::string_view w) noexcept {
  return w == "this" || w == "super" || w == "true" || w == "false" || w == "null";
}

// Keywords after which a `{` opens a statement block rather than an object
// literal.
constexpr bool keyword_precedes_block(std::string_view w) noexcept {
  return w == "else" || w == "do" || w == "try" || w == "finally";
}

// Keywords whose `(` is a CONTROL HEAD: `if (x) /re/` is a regex, `(x) / 2` is
// division, and the only difference is this word.
constexpr bool keyword_takes_control_paren(std::string_view w) noexcept {
  return w == "if" || w == "while" || w == "for" || w == "with" || w == "switch" ||
         w == "catch";
}

constexpr bool is_keyword(std::string_view w) noexcept {
  // Bucket by length before comparing. Measured on ctjs, replacing the linear
  // scan with a hash was worth nothing (38.30 -> 39.20 ms) because forty short
  // comparisons short-circuit on length anyway - so this does the same thing
  // the cheap way rather than pretending a hash would help.
  for (std::string_view k : keywords) {
    if (k.size() == w.size() && k[0] == w[0] && k == w) { return true; }
  }
  return false;
}

//
// The punctuators, longest first so that a linear scan yields longest-match.
//
// FIRST BYTE COMPARED FIRST. On ctjs, substr()-ing and comparing all 56 of
// these - with `(`, `)`, `;`, `,`, `.` at the END of the table - was 44% of
// lexing, and comparing one byte first was a 1.95x on the whole lexer
// (ctjs 8b30d84). The same trap is avoided here by construction.
//
constexpr std::string_view punctuators[] = {
    ">>>=",
    // `?\?=` rather than `??=`: the two question marks would otherwise be read
    // as the start of a trigraph. ctjs escapes it the same way.
    "...", "===", "!==", "**=", "<<=", ">>=", ">>>", "&&=", "||=", "?\?=",
    "=>", "==", "!=", "<=", ">=", "&&", "||", "??", "?.", "++", "--",
    "+=", "-=", "*=", "/=", "%=", "&=", "|=", "^=", "**", "<<", ">>",
    "{", "}", "(", ")", "[", "]", ";", ",", ".", "?", ":", "=",
    "+", "-", "*", "/", "%", "<", ">", "!", "~", "&", "|", "^"};

//
// The context stack.
//
// This is what makes `/` and `}` decidable. Each open bracket pushes what KIND
// of bracket it was, and the matching close pops it and says what may follow.
//
enum class ctx_kind : uint8_t {
  /** `{` of a statement block. A regex MAY start after the matching `}`. */
  block_statement,
  /** `{` of an object literal. The `}` produces a value, so division follows. */
  block_expression,
  /** `(` of if/while/for/with/switch/catch. A regex MAY start after the `)`. */
  paren_control,
  /** Any other `(`. It produces a value, so division follows the `)`. */
  paren_expression,
  /** `[`. Produces a value. */
  bracket,
  /** `${` inside a template. Its `}` resumes template scanning, it does not end a block. */
  template_substitution,
};

//
// THE SCANNER POLICY.
//
// Everything above this point is decision-making - what a token IS - and it is
// inherently serial. Everything a Scanner does is the opposite: skipping over a
// RUN of bytes that cannot possibly contain a decision. Those runs are where
// the time goes and where 64 bytes at a time beats one byte at a time.
//
// There are exactly two implementations and they must agree on every input:
// scalar_scanner below, and the per-architecture SIMD one. jslex-diff runs the
// same corpus through both and requires identical token streams, so "the fast
// one is subtly different" is a test failure rather than a bug report.
//
// A Scanner must provide:
//
//   size_t skip_whitespace(size_t p, bool &saw_newline)  first non-whitespace >= p
//   size_t skip_id_part(size_t p)                        first non-identifier byte >= p
//   size_t find_line_end(size_t p)                       first LF or CR >= p, else len
//   size_t find_block_comment_end(size_t p, bool &saw_newline)  just past the `*/`, else len
//   size_t find_string_stop(size_t p, uint8_t quote)     first quote, backslash or line end
//   size_t find_template_stop(size_t p)                  first backtick, backslash or `$`
//
// Note what is NOT here: numbers, regex bodies and punctuators stay byte-at-a-
// time in both. They are short and rare enough that a mask lookup would cost
// more than it saves, and keeping them in one place keeps the two backends
// trivially in agreement about them.
//
class scalar_scanner {
public:
  scalar_scanner(const uint8_t *buf, size_t len) noexcept : src(buf), n(len) {}

  size_t skip_whitespace(size_t p, bool &saw_newline) const noexcept {
    while (p < n && is_whitespace(src[p])) {
      if (is_line_terminator(src[p])) { saw_newline = true; }
      p++;
    }
    return p;
  }
  size_t skip_id_part(size_t p) const noexcept {
    while (p < n && is_id_part(src[p])) { p++; }
    return p;
  }
  size_t find_line_end(size_t p) const noexcept {
    while (p < n && !is_line_terminator(src[p])) { p++; }
    return p;
  }
  size_t find_block_comment_end(size_t p, bool &saw_newline) const noexcept {
    while (p < n) {
      if (src[p] == '*' && p + 1 < n && src[p + 1] == '/') { return p + 2; }
      if (is_line_terminator(src[p])) { saw_newline = true; }
      p++;
    }
    return n;
  }
  size_t find_string_stop(size_t p, uint8_t quote) const noexcept {
    while (p < n && src[p] != quote && src[p] != '\\' && !is_line_terminator(src[p])) { p++; }
    return p;
  }
  size_t find_template_stop(size_t p) const noexcept {
    while (p < n && src[p] != '`' && src[p] != '\\' && src[p] != '$') { p++; }
    return p;
  }

private:
  const uint8_t *src;
  size_t n;
};

template <class Scanner>
class lexer_impl {
public:
  lexer_impl(const uint8_t *buf, size_t len, std::vector<token> &out, report *rep) noexcept
      : src(buf), n(len), tokens(out), rep(rep), scan(buf, len) {}

  void run() noexcept;

private:
  const uint8_t *src;
  size_t n;
  std::vector<token> &tokens;
  report *rep;
  Scanner scan;

  size_t i = 0;
  /** Whether a line terminator has been seen since the last emitted token. */
  bool pending_newline = false;

  // The context stack. A small inline capacity would be a fair optimisation
  // later; deeply nested brackets are not what makes bundles big.
  std::vector<ctx_kind> ctx;

  /**
   * Whether a `/` at the current position starts a REGEX rather than dividing.
   * Maintained as tokens are emitted, which is the only way to know it.
   */
  bool expr_allowed = true;

  //
  // What the NEXT open bracket would mean, decided by the token just emitted.
  // Both are read when that bracket is pushed and rewritten on every token.
  //
  /** Whether a `(` here is a control head: the `(` of if/while/for/with/switch/catch. */
  bool paren_is_control = false;
  /**
   * Whether a `{` here opens a statement block rather than an object literal.
   * True at the start of the program, because a program starts in statement
   * position - `{}` at the top of a file is an empty block, not an empty object.
   */
  bool brace_is_block = true;

  std::string_view lexeme_of(size_t start, size_t end) const noexcept {
    return std::string_view(reinterpret_cast<const char *>(src) + start, end - start);
  }

  void emit(token_kind kind, size_t start, size_t end, uint16_t flags = flag_none) noexcept {
    if (pending_newline) { flags = uint16_t(flags | flag_newline_before); }
    pending_newline = false;
    tokens.push_back(token{uint32_t(start), uint32_t(end - start), kind, flags});
    update_context(kind, start, end);
  }

  /** Update expr_allowed and the bracket stack in light of the token just emitted. */
  void update_context(token_kind kind, size_t start, size_t end) noexcept;

  void skip_trivia() noexcept;
  void lex_identifier_or_keyword() noexcept;
  void lex_number() noexcept;
  void lex_string(uint8_t quote) noexcept;
  void lex_template_piece(bool is_continuation) noexcept;
  void lex_regex() noexcept;
  bool lex_punctuator() noexcept;

  void note_skip(size_t at) noexcept {
    if (rep != nullptr) {
      if (rep->skipped == 0) { rep->first_skip = uint32_t(at); }
      rep->skipped++;
    }
  }
  void note_unterminated() noexcept {
    if (rep != nullptr) { rep->unterminated++; }
  }
};

//
// Trivia: whitespace and both comment forms.
//
// A line terminator anywhere in here - INCLUDING INSIDE A BLOCK COMMENT, which
// is the case people forget - sets the newline-before flag on the next token.
// `a = b /* \n */ ++c` really does have a line break before `++` as far as
// automatic semicolon insertion is concerned.
//
template <class Scanner>
void lexer_impl<Scanner>::skip_trivia() noexcept {
  for (;;) {
    i = scan.skip_whitespace(i, pending_newline);
    if (i + 1 < n && src[i] == '/' && src[i + 1] == '/') {
      // The terminator itself is left for the whitespace skip on the next turn
      // round the loop, which is what sets pending_newline.
      i = scan.find_line_end(i + 2);
      continue;
    }
    if (i + 1 < n && src[i] == '/' && src[i + 1] == '*') {
      const size_t end = scan.find_block_comment_end(i + 2, pending_newline);
      if (end >= n) { note_unterminated(); i = n; }
      else { i = end; }
      continue;
    }
    return;
  }
}

template <class Scanner>
void lexer_impl<Scanner>::lex_identifier_or_keyword() noexcept {
  const size_t start = i;
  const bool private_name = src[i] == '#';
  if (private_name) { i++; }
  uint16_t flags = flag_none;
  for (;;) {
    // The common case by a wide margin: a plain run of identifier bytes, and
    // the single place where 64-bytes-at-a-time is worth the most, because
    // identifiers are the most numerous token in real code.
    i = scan.skip_id_part(i);
    if (i >= n) { break; }
    // A unicode escape is part of the identifier: `abc` is `abc`. Rare,
    // but legal, and cheap to accept.
    if (src[i] == '\\' && i + 1 < n && src[i + 1] == 'u') {
      flags |= flag_has_escapes;
      i += 2;
      if (i < n && src[i] == '{') {
        while (i < n && src[i] != '}') { i++; }
        if (i < n) { i++; }
      } else {
        for (int k = 0; k < 4 && i < n && is_hex(src[i]); k++) { i++; }
      }
      continue;
    }
    break;
  }
  if (private_name) { emit(token_kind::private_name, start, i, flags); return; }
  const std::string_view w = lexeme_of(start, i);
  const bool kw = (flags & flag_has_escapes) == 0 && is_keyword(w);
  emit(kw ? token_kind::keyword : token_kind::identifier, start, i, flags);
}

//
// Numeric literals, for real this time: hex, binary, octal, legacy octal,
// decimals, exponents, numeric separators and BigInt.
//
// ctjs lexes these as `while (is_digit || '.')`, which makes `1.2.3` a single
// number and has no idea what 0b1010 or 1_000_000n are. That is one of the
// differences this lexer introduces on purpose, and the harness reports it as
// a named category rather than a surprise.
//
template <class Scanner>
void lexer_impl<Scanner>::lex_number() noexcept {
  const size_t start = i;
  uint16_t flags = flag_none;
  bool is_float = false;

  auto digits = [&](bool (*pred)(uint8_t)) {
    while (i < n && (pred(src[i]) || src[i] == '_')) { i++; }
  };

  if (src[i] == '0' && i + 1 < n && (src[i + 1] | 0x20) == 'x') {
    i += 2; digits(is_hex);
  } else if (src[i] == '0' && i + 1 < n && (src[i + 1] | 0x20) == 'b') {
    i += 2; digits(is_binary);
  } else if (src[i] == '0' && i + 1 < n && (src[i + 1] | 0x20) == 'o') {
    i += 2; digits(is_octal);
  } else if (src[i] == '0' && i + 1 < n && is_digit(src[i + 1])) {
    // Legacy octal (017) or a decimal with a leading zero (089). Both are
    // errors in strict mode; the lexer flags rather than judges.
    flags |= flag_legacy_octal;
    digits(is_digit);
    if (i < n && (src[i] == '.' || (src[i] | 0x20) == 'e')) { flags &= uint16_t(~flag_legacy_octal); }
  } else {
    digits(is_digit);
    // A `.` is part of the number only if this is not `1..toString()` and not
    // the `.` of a member access on an integer.
    if (i < n && src[i] == '.') {
      is_float = true;
      i++;
      digits(is_digit);
    }
    if (i < n && (src[i] | 0x20) == 'e') {
      const size_t save = i;
      i++;
      if (i < n && (src[i] == '+' || src[i] == '-')) { i++; }
      if (i < n && is_digit(src[i])) { digits(is_digit); is_float = true; }
      else { i = save; }   // `1e` is `1` followed by the identifier `e`
    }
  }

  if (!is_float && i < n && src[i] == 'n') { flags |= flag_bigint; i++; }

  emit(token_kind::number, start, i, flags);
}

template <class Scanner>
void lexer_impl<Scanner>::lex_string(uint8_t quote) noexcept {
  const size_t start = i;
  uint16_t flags = flag_none;
  i++;   // opening quote
  bool closed = false;
  for (;;) {
    // Jump to the next byte that could possibly matter. String bodies are one
    // of the long runs where this is worth the most - and looking for the
    // backslash rather than pre-computing an escape mask is what keeps the
    // scanner stateless, so blocks need no cross-block carry at all.
    i = scan.find_string_stop(i, quote);
    if (i >= n) { break; }
    const uint8_t c = src[i];
    if (c == '\\') {
      flags |= flag_has_escapes;
      // A backslash escapes the next byte whatever it is, including a line
      // terminator (a line continuation) and including the quote.
      i += (i + 1 < n) ? 2 : 1;
      continue;
    }
    if (c == quote) { i++; closed = true; }
    // Otherwise it is an unescaped line terminator, which ends a normal string
    // literal. Without that an unclosed quote swallows the rest of the file.
    break;
  }
  if (!closed) { flags |= flag_unterminated; note_unterminated(); }
  emit(token_kind::string, start, i, flags);
}

//
// One PIECE of a template literal.
//
// `a ${b} c ${d} e` lexes as template_head, b, template_middle, d,
// template_tail - five tokens, not one. Between the pieces the lexer returns
// to ordinary JavaScript, which is what lets `${1 + 2}` be an expression
// instead of text, and what makes a nested template inside a substitution work
// at all.
//
// `is_continuation` says whether we are starting at a backtick (head or full)
// or at the `}` that closed a substitution (middle or tail).
//
template <class Scanner>
void lexer_impl<Scanner>::lex_template_piece(bool is_continuation) noexcept {
  const size_t start = i;
  uint16_t flags = flag_none;
  i++;   // the ` or the }
  bool saw_substitution = false;
  bool closed = false;
  for (;;) {
    // Line terminators are legal inside a template, unlike a normal string, so
    // they are NOT a stop and they must not touch pending_newline either: that
    // flag describes what came before this token, and a newline in the middle
    // of a multi-line template would otherwise clear it.
    i = scan.find_template_stop(i);
    if (i >= n) { break; }
    const uint8_t c = src[i];
    if (c == '\\') { flags |= flag_has_escapes; i += (i + 1 < n) ? 2 : 1; continue; }
    if (c == '`') { i++; closed = true; break; }
    if (c == '$') {
      if (i + 1 < n && src[i + 1] == '{') {
        i += 2;
        saw_substitution = true;
        closed = true;
        break;
      }
      i++;   // a `$` not followed by `{` is ordinary template text
      continue;
    }
    i++;
  }
  if (!closed) { flags |= flag_unterminated; note_unterminated(); }

  token_kind kind;
  if (is_continuation) {
    kind = saw_substitution ? token_kind::template_middle : token_kind::template_tail;
  } else {
    kind = saw_substitution ? token_kind::template_head : token_kind::template_full;
  }
  emit(kind, start, i, flags);

  // A head or a middle opens a substitution, and everything until the matching
  // `}` is ordinary JavaScript. Pushing it on the same stack as the brackets is
  // what makes `${ {a:1} }` and `${ `${x}` }` come out right.
  if (saw_substitution) { ctx.push_back(ctx_kind::template_substitution); }
}

template <class Scanner>
void lexer_impl<Scanner>::lex_regex() noexcept {
  const size_t start = i;
  uint16_t flags = flag_none;
  i++;   // opening slash
  bool in_class = false;
  bool closed = false;
  while (i < n) {
    const uint8_t c = src[i];
    if (c == '\\') { flags |= flag_has_escapes; i += (i + 1 < n) ? 2 : 1; continue; }
    // A regex literal cannot span a line. Bailing here stops one stray `/`
    // from eating the rest of the file.
    if (is_line_terminator(c)) { break; }
    if (c == '[') { in_class = true; i++; continue; }
    if (c == ']') { in_class = false; i++; continue; }
    // THE `/` INSIDE A CHARACTER CLASS DOES NOT CLOSE THE REGEX. /[/]/ is one
    // token, and getting this wrong is how a lexer eats the rest of a line.
    if (c == '/' && !in_class) { i++; closed = true; break; }
    i++;
  }
  if (!closed) { flags |= flag_unterminated; note_unterminated(); }
  // Flags: g, i, m, s, u, y, d, v - lexed as an identifier run so that an
  // unknown flag is the parser's problem rather than a re-lex.
  i = scan.skip_id_part(i);
  emit(token_kind::regex, start, i, flags);
}

template <class Scanner>
bool lexer_impl<Scanner>::lex_punctuator() noexcept {
  const uint8_t c = src[i];
  for (std::string_view p : punctuators) {
    if (uint8_t(p[0]) != c) { continue; }
    if (i + p.size() <= n && std::memcmp(src + i, p.data(), p.size()) == 0) {
      // `?.` followed by a digit is the conditional operator, not optional
      // chaining: `a?.5:b` is `a ? .5 : b`. One character of lookahead is the
      // whole fix, and without it the ternary silently becomes a syntax error.
      if (p == "?." && i + 2 < n && is_digit(src[i + 2])) { continue; }
      const size_t start = i;
      i += p.size();
      emit(token_kind::punctuator, start, i);
      return true;
    }
  }
  return false;
}

//
// The context update. This is the whole regex-versus-division decision, and it
// is the reason a boolean is not enough.
//
template <class Scanner>
void lexer_impl<Scanner>::update_context(token_kind kind, size_t start, size_t end) noexcept {
  // These two describe the state left by the PREVIOUS token, and they are what
  // an open bracket in THIS one has to read. Capture them before the new values
  // overwrite them - `if` sets paren_is_control, and it is the `(` arriving one
  // token later that consumes it.
  const bool paren_was_control = paren_is_control;
  const bool brace_was_block = brace_is_block;

  // The new values describe the state AFTER this token, and are rebuilt from
  // scratch every time rather than left to decay.
  bool next_paren_is_control = false;
  bool next_brace_is_block = false;

  switch (kind) {
    case token_kind::number:
    case token_kind::string:
    case token_kind::regex:
    case token_kind::identifier:
    case token_kind::private_name:
    case token_kind::template_full:
    case token_kind::template_tail:
      // A value. What follows a value is an operator, so `/` divides.
      expr_allowed = false;
      break;

    case token_kind::template_head:
    case token_kind::template_middle:
      // We are now inside `${`, at the start of an expression.
      expr_allowed = true;
      break;

    case token_kind::keyword: {
      const std::string_view w = lexeme_of(start, end);
      expr_allowed = !is_value_keyword(w);
      next_paren_is_control = keyword_takes_control_paren(w);
      // `else {`, `do {`, `try {`, `finally {` all open blocks.
      next_brace_is_block = keyword_precedes_block(w);
      break;
    }

    case token_kind::punctuator: {
      const std::string_view p = lexeme_of(start, end);
      if (p == "(") {
        // Whether this paren is a control head was decided by the token before
        // it, which the previous update_context recorded.
        ctx.push_back(paren_was_control ? ctx_kind::paren_control
                                        : ctx_kind::paren_expression);
        expr_allowed = true;
        break;
      }
      if (p == "[") { ctx.push_back(ctx_kind::bracket); expr_allowed = true; break; }
      if (p == "{") {
        ctx.push_back(brace_was_block ? ctx_kind::block_statement : ctx_kind::block_expression);
        expr_allowed = true;
        // Inside a fresh block we are back in statement position.
        next_brace_is_block = brace_was_block;
        break;
      }
      if (p == ")") {
        const ctx_kind popped = ctx.empty() ? ctx_kind::paren_expression : ctx.back();
        if (!ctx.empty()) { ctx.pop_back(); }
        // `if (a) /re/` is a regex; `(a) / 2` is division. Same character,
        // opposite meaning, and only the stack knows which.
        expr_allowed = (popped == ctx_kind::paren_control);
        // ...and `if (a) { }` is a block where `(a) { }` is not valid at all.
        next_brace_is_block = (popped == ctx_kind::paren_control);
        break;
      }
      if (p == "]") {
        if (!ctx.empty()) { ctx.pop_back(); }
        expr_allowed = false;
        break;
      }
      if (p == "}") {
        const ctx_kind popped = ctx.empty() ? ctx_kind::block_statement : ctx.back();
        if (!ctx.empty()) { ctx.pop_back(); }
        // `if(a){}/re/` is a regex - a block produces no value. `({})/2`
        // divides - an object literal does.
        expr_allowed = (popped == ctx_kind::block_statement);
        next_brace_is_block = true;
        break;
      }
      if (p == "++" || p == "--") {
        // Increment and decrement leave expr_allowed ALONE, which is the whole
        // trick. `a++ / 2` divides because a VALUE preceded the `++`; `++a`
        // expects an operand because an OPERATOR did. The token itself cannot
        // tell postfix from prefix - and it does not have to, because whatever
        // came before already set the flag correctly.
        break;
      }
      if (p == ";") { expr_allowed = true; next_brace_is_block = true; break; }
      if (p == "=>") {
        // An arrow body: `x => { }` is a block, `x => ({})` needs the parens
        // precisely because of this.
        expr_allowed = true;
        next_brace_is_block = true;
        break;
      }
      if (p == ":") {
        // `case 1: { }` and `label: { }` are blocks; `{ a: { } }` is an object
        // literal inside an object literal. The enclosing context is what
        // separates them.
        expr_allowed = true;
        next_brace_is_block = ctx.empty() || ctx.back() != ctx_kind::block_expression;
        break;
      }
      // Every other punctuator is an operator, and an operand follows it.
      expr_allowed = true;
      break;
    }

    case token_kind::end:
      break;
  }

  paren_is_control = next_paren_is_control;
  brace_is_block = next_brace_is_block;
}

template <class Scanner>
void lexer_impl<Scanner>::run() noexcept {
  for (;;) {
    skip_trivia();
    if (i >= n) { break; }

    const uint8_t c = src[i];

    // A `}` that closes a template substitution is not a punctuator at all -
    // it is the start of the next piece of the template.
    if (c == '}' && !ctx.empty() && ctx.back() == ctx_kind::template_substitution) {
      ctx.pop_back();
      lex_template_piece(/*is_continuation=*/true);
      continue;
    }

    if (is_id_start(c) ||
        (c == '#' && i + 1 < n && is_id_start(src[i + 1]))) {
      lex_identifier_or_keyword();
      continue;
    }
    if (is_digit(c) || (c == '.' && i + 1 < n && is_digit(src[i + 1]))) {
      lex_number();
      continue;
    }
    if (c == '"' || c == '\'') { lex_string(c); continue; }
    if (c == '`') { lex_template_piece(/*is_continuation=*/false); continue; }
    if (c == '/' && expr_allowed) { lex_regex(); continue; }

    if (lex_punctuator()) { continue; }

    // A byte matching nothing at all. Skipping keeps the lexer total, which is
    // what stops one bad script from taking a page down - but it is counted
    // and reported, because a lexer that loses input silently is worse than
    // one that fails.
    note_skip(i);
    i++;
  }

  tokens.push_back(token{uint32_t(n), 0, token_kind::end,
                         uint16_t(pending_newline ? flag_newline_before : flag_none)});
}

} // namespace jslex_impl
} // unnamed namespace


} // namespace SIMDJSON_IMPLEMENTATION
} // namespace simdjson

#endif // SIMDJSON_SRC_GENERIC_JSLEX_JS_LEXER_IMPL_H
