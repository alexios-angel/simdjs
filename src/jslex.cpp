#ifndef SIMDJSON_SRC_JSLEX_CPP
#define SIMDJSON_SRC_JSLEX_CPP

#ifndef SIMDJSON_CONDITIONAL_INCLUDE
#include <base.h>
#endif // SIMDJSON_CONDITIONAL_INCLUDE

#include <simdjson/jslex.h>
// For get_active_implementation(). jslex.cpp is pulled into the amalgamated
// translation unit before implementation.cpp, so the declaration has to come
// from the header rather than from include order.
#include <simdjson/implementation.h>

// The architecture-independent half of the JavaScript lexer: the entry point,
// and the dispatch that picks a scanner.
//
// The lexer BODY lives in generic/jslex/js_lexer_impl.h and is a template over
// its scanner, so there is exactly one copy of the rules that decide what a
// token is. Only the run-skipping changes between implementations, which is
// what makes "the fast path lexes differently from the slow one" a thing the
// differential harness can rule out rather than a thing to worry about.

namespace simdjson {

// Each architecture that implements a SIMD scanner exports one of these, from
// its own namespace beside the JSON entry points. They are declared here rather
// than in a public header because nothing outside this file should be choosing
// an implementation.
#if SIMDJSON_IMPLEMENTATION_HASWELL
namespace haswell {
error_code jslex_lex(const uint8_t *source, size_t len, std::vector<jslex::token> &out,
                     jslex::report *out_report) noexcept;
} // namespace haswell
#endif
#if SIMDJSON_IMPLEMENTATION_FALLBACK
namespace fallback {
error_code jslex_lex(const uint8_t *source, size_t len, std::vector<jslex::token> &out,
                     jslex::report *out_report) noexcept;
} // namespace fallback
#endif

namespace jslex {

const char *kind_name(token_kind kind) noexcept {
  switch (kind) {
    case token_kind::end: return "end";
    case token_kind::identifier: return "identifier";
    case token_kind::private_name: return "private_name";
    case token_kind::keyword: return "keyword";
    case token_kind::number: return "number";
    case token_kind::string: return "string";
    case token_kind::template_full: return "template_full";
    case token_kind::template_head: return "template_head";
    case token_kind::template_middle: return "template_middle";
    case token_kind::template_tail: return "template_tail";
    case token_kind::regex: return "regex";
    case token_kind::punctuator: return "punctuator";
  }
  return "?";
}

/**
 * The scalar entry point, reachable BY NAME.
 *
 * The differential harness has to be able to ask for this specifically: "the
 * fast path agrees with whatever the CPU happened to pick" is not a test,
 * because on a machine with AVX2 that compares a thing with itself.
 */
simdjson_warn_unused error_code lex_scalar(const uint8_t *source, size_t len,
                                           std::vector<token> &out, report *out_report) noexcept {
#if SIMDJSON_IMPLEMENTATION_FALLBACK
  return fallback::jslex_lex(source, len, out, out_report);
#else
  (void)source; (void)len; (void)out; (void)out_report;
  return UNSUPPORTED_ARCHITECTURE;
#endif
}

simdjson_warn_unused error_code lex(const uint8_t *source, size_t len,
                                    std::vector<token> &out, report *out_report) noexcept {
#if SIMDJSON_IMPLEMENTATION_HASWELL
  // Ask simdjson's own runtime detection rather than repeating a CPUID dance.
  // If the implementation it picked is one we have a scanner for, use it.
  {
    const implementation *active = get_active_implementation();
    if (active != nullptr && active->name() == "haswell") {
      return haswell::jslex_lex(source, len, out, out_report);
    }
  }
#endif
  return lex_scalar(source, len, out, out_report);
}

} // namespace jslex
} // namespace simdjson

#endif // SIMDJSON_SRC_JSLEX_CPP
