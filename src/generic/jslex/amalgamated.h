#if defined(SIMDJSON_CONDITIONAL_INCLUDE) && !defined(SIMDJSON_SRC_GENERIC_JSLEX_DEPENDENCIES_H)
#error generic/jslex/dependencies.h must be included before generic/jslex/amalgamated.h!
#endif

#include <generic/jslex/base.h>
#include <generic/jslex/js_character_block.h>
#include <generic/jslex/js_lexer_impl.h>
#include <generic/jslex/js_simd_scanner.h>
