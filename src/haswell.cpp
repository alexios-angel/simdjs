#ifndef SIMDJSON_SRC_HASWELL_CPP
#define SIMDJSON_SRC_HASWELL_CPP

#ifndef SIMDJSON_CONDITIONAL_INCLUDE
#include <base.h>
#endif // SIMDJSON_CONDITIONAL_INCLUDE

#include <simdjson/haswell.h>
#include <simdjson/haswell/implementation.h>

#include <simdjson/haswell/begin.h>
#include <generic/amalgamated.h>
#include <generic/stage1/amalgamated.h>
#include <generic/stage2/amalgamated.h>
#include <generic/jslex/amalgamated.h>

//
// Stage 1
//

namespace simdjson {
namespace SIMDJSON_IMPLEMENTATION {

simdjson_warn_unused error_code implementation::create_dom_parser_implementation(
  size_t capacity,
  size_t max_depth,
  std::unique_ptr<internal::dom_parser_implementation>& dst
) const noexcept {
  dst.reset( new (std::nothrow) dom_parser_implementation() );
  if (!dst) { return MEMALLOC; }
  if (auto err = dst->set_capacity(capacity))
    return err;
  if (auto err = dst->set_max_depth(max_depth))
    return err;
  return SUCCESS;
}

namespace {

using namespace simd;

// This identifies structural characters (comma, colon, braces, brackets),
// and ASCII white-space ('\r','\n','\t',' ').
simdjson_inline json_character_block json_character_block::classify(const simd::simd8x64<uint8_t>& in) {
  // These lookups rely on the fact that anything < 127 will match the lower 4 bits, which is why
  // we can't use the generic lookup_16.
  const auto whitespace_table = simd8<uint8_t>::repeat_16(' ', 100, 100, 100, 17, 100, 113, 2, 100, '\t', '\n', 112, 100, '\r', 100, 100);

  // The 6 operators (:,[]{}) have these values:
  //
  // , 2C
  // : 3A
  // [ 5B
  // { 7B
  // ] 5D
  // } 7D
  //
  // If you use | 0x20 to turn [ and ] into { and }, the lower 4 bits of each character is unique.
  // We exploit this, using a simd 4-bit lookup to tell us which character match against, and then
  // match it (against | 0x20).
  //
  // To prevent recognizing other characters, everything else gets compared with 0, which cannot
  // match due to the | 0x20.
  //
  // NOTE: Due to the | 0x20, this ALSO treats <FF> and <SUB> (control characters 0C and 1A) like ,
  // and :. This gets caught in stage 2, which checks the actual character to ensure the right
  // operators are in the right places.
  const auto op_table = simd8<uint8_t>::repeat_16(
    0, 0, 0, 0,
    0, 0, 0, 0,
    0, 0, ':', '{', // : = 3A, [ = 5B, { = 7B
    ',', '}', 0, 0  // , = 2C, ] = 5D, } = 7D
  );

  // We compute whitespace and op separately. If later code only uses one or the
  // other, given the fact that all functions are aggressively inlined, we can
  // hope that useless computations will be omitted. This is namely case when
  // minifying (we only need whitespace).

  const uint64_t whitespace = in.eq({
    _mm256_shuffle_epi8(whitespace_table, in.chunks[0]),
    _mm256_shuffle_epi8(whitespace_table, in.chunks[1])
  });
  // Turn [ and ] into { and }
  const simd8x64<uint8_t> curlified{
    in.chunks[0] | 0x20,
    in.chunks[1] | 0x20
  };
  const uint64_t op = curlified.eq({
    _mm256_shuffle_epi8(op_table, in.chunks[0]),
    _mm256_shuffle_epi8(op_table, in.chunks[1])
  });

  return { whitespace, op };
}

// Extract one class bit from a pair of classified chunks into a 64-bit mask.
simdjson_inline uint64_t js_class_bits(const simd8<uint8_t> cls0, const simd8<uint8_t> cls1, const uint8_t bit) {
  const simd8<uint8_t> want = simd8<uint8_t>::splat(bit);
  return simd8x64<bool>(cls0.any_bits_set(want), cls1.any_bits_set(want)).to_bitmask();
}

// The JavaScript character classifier. See src/generic/jslex/js_character_block.h
// for why JavaScript needs a different mask set from JSON, and for the measured
// candidate densities that make the serial resolver downstream affordable.
//
// The six collision-prone region delimiters come out of ONE pair of nibble
// lookups rather than six broadcast compares - the two-table trick the UTF-8
// checker uses. `*`, `$`, `{` and `}` stay as plain compares ON PURPOSE: adding
// them to the table makes `-` (0x2D) collide with `}` (0x7D) and `*` (0x2A)
// with LF (0x0A), which is a false region hit on the two most common operators
// in the language.
simdjson_inline js_character_block js_character_block::classify(const simd::simd8x64<uint8_t>& in) {
  // One bit per region-delimiter class.
  constexpr uint8_t CLS_SQ    = 0x01; // '          0x27
  constexpr uint8_t CLS_DQ    = 0x02; // "          0x22
  constexpr uint8_t CLS_BT    = 0x04; // `          0x60
  constexpr uint8_t CLS_SLASH = 0x08; // /          0x2F
  constexpr uint8_t CLS_LEND  = 0x10; // LF 0x0A and CR 0x0D
  constexpr uint8_t CLS_BSL   = 0x20; // backslash  0x5C

  // Indexed by the LOW nibble: every class whose character has that low nibble.
  // Low A and low D are ambiguous here (LF vs `*`, CR vs `-` and `}`); the
  // high-nibble table resolves them.
  const simd8<uint8_t> low_table = simd8<uint8_t>::repeat_16(
    CLS_BT, 0, CLS_DQ,   0,       0,        0, 0, CLS_SQ,    // 0..7
    0,      0, CLS_LEND, 0, CLS_BSL, CLS_LEND, 0, CLS_SLASH  // 8..F
  );
  // Indexed by the HIGH nibble. Entries 8..F are zero, so no byte > 127 can
  // classify as a delimiter - which _mm256_shuffle_epi8 would also give us by
  // zeroing whenever the index's high bit is set.
  const simd8<uint8_t> high_table = simd8<uint8_t>::repeat_16(
    CLS_LEND, 0, uint8_t(CLS_DQ | CLS_SQ | CLS_SLASH), 0, 0, CLS_BSL, CLS_BT, 0, // 0..7
    0,        0, 0,                                    0, 0, 0,       0,      0  // 8..F
  );

  // Deliberately NOT masking the input to 4 bits before the low lookup: letting
  // shuffle_epi8 zero on a set high bit is what keeps 0x8A (a UTF-8
  // continuation byte) from being read as an LF.
  const simd8<uint8_t> cls0 = in.chunks[0].lookup_16(low_table) & in.chunks[0].shr<4>().lookup_16(high_table);
  const simd8<uint8_t> cls1 = in.chunks[1].lookup_16(low_table) & in.chunks[1].shr<4>().lookup_16(high_table);

  // JavaScript whitespace is space, TAB, LF, VT, FF, CR - ctjs's set
  // (vparse.hpp:114), two characters wider than JSON's. Same low-nibble trick
  // json_character_block uses above; the filler values are chosen so no filler
  // can equal a byte carrying that low nibble.
  const simd8<uint8_t> whitespace_table = simd8<uint8_t>::repeat_16(
    ' ', 100, 100, 100, 17, 100, 113, 2,
    100, '\t', '\n', '\v', '\f', '\r', 100, 100
  );
  const uint64_t whitespace = in.eq({
    _mm256_shuffle_epi8(whitespace_table, in.chunks[0]),
    _mm256_shuffle_epi8(whitespace_table, in.chunks[1])
  });

  // Identifier characters. `| 0x20` folds A-Z onto a-z, and nothing outside
  // those two ranges lands inside a-z, so one range test covers both cases.
  const simd8x64<uint8_t> lowered{ in.chunks[0] | 0x20, in.chunks[1] | 0x20 };
  const uint64_t alpha = simd8x64<bool>(
    (lowered.chunks[0] >= uint8_t('a')) & (lowered.chunks[0] <= uint8_t('z')),
    (lowered.chunks[1] >= uint8_t('a')) & (lowered.chunks[1] <= uint8_t('z'))
  ).to_bitmask();
  const uint64_t digit = simd8x64<bool>(
    (in.chunks[0] >= uint8_t('0')) & (in.chunks[0] <= uint8_t('9')),
    (in.chunks[1] >= uint8_t('0')) & (in.chunks[1] <= uint8_t('9'))
  ).to_bitmask();
  // Every byte > 127 is an identifier character. That is ctjs's rule, not
  // ID_Continue, and copying it exactly is what lets the differential test
  // demand identical streams over a bundle with Greek identifiers.
  const uint64_t non_ascii = simd8x64<bool>(
    in.chunks[0] >= uint8_t(0x80),
    in.chunks[1] >= uint8_t(0x80)
  ).to_bitmask();

  const uint64_t dollar = in.eq('$');

  return {
    /* _single_quote */ js_class_bits(cls0, cls1, CLS_SQ),
    /* _double_quote */ js_class_bits(cls0, cls1, CLS_DQ),
    /* _backtick     */ js_class_bits(cls0, cls1, CLS_BT),
    /* _slash        */ js_class_bits(cls0, cls1, CLS_SLASH),
    /* _star         */ in.eq('*'),
    /* _line_end     */ js_class_bits(cls0, cls1, CLS_LEND),
    /* _backslash    */ js_class_bits(cls0, cls1, CLS_BSL),
    /* _dollar       */ dollar,
    /* _brace_open   */ in.eq('{'),
    /* _brace_close  */ in.eq('}'),
    /* _whitespace   */ whitespace,
    /* _id_part      */ alpha | digit | non_ascii | in.eq('_') | dollar
  };
}

simdjson_inline bool is_ascii(const simd8x64<uint8_t>& input) {
  return input.reduce_or().is_ascii();
}

simdjson_unused simdjson_inline simd8<bool> must_be_continuation(const simd8<uint8_t> prev1, const simd8<uint8_t> prev2, const simd8<uint8_t> prev3) {
  simd8<uint8_t> is_second_byte = prev1.saturating_sub(0xc0u-1); // Only 11______ will be > 0
  simd8<uint8_t> is_third_byte  = prev2.saturating_sub(0xe0u-1); // Only 111_____ will be > 0
  simd8<uint8_t> is_fourth_byte = prev3.saturating_sub(0xf0u-1); // Only 1111____ will be > 0
  // Caller requires a bool (all 1's). All values resulting from the subtraction will be <= 64, so signed comparison is fine.
  return simd8<int8_t>(is_second_byte | is_third_byte | is_fourth_byte) > int8_t(0);
}

simdjson_inline simd8<uint8_t> must_be_2_3_continuation(const simd8<uint8_t> prev2, const simd8<uint8_t> prev3) {
  simd8<uint8_t> is_third_byte  = prev2.saturating_sub(0xe0u-0x80); // Only 111_____ will be >= 0x80
  simd8<uint8_t> is_fourth_byte = prev3.saturating_sub(0xf0u-0x80); // Only 1111____ will be >= 0x80
  return is_third_byte | is_fourth_byte;
}

} // unnamed namespace
} // namespace SIMDJSON_IMPLEMENTATION
} // namespace simdjson

//
// Stage 2
//

//
// Implementation-specific overrides
//
namespace simdjson {
namespace SIMDJSON_IMPLEMENTATION {

simdjson_warn_unused error_code implementation::minify(const uint8_t *buf, size_t len, uint8_t *dst, size_t &dst_len) const noexcept {
  return haswell::stage1::json_minifier::minify<128>(buf, len, dst, dst_len);
}

simdjson_warn_unused error_code dom_parser_implementation::stage1(const uint8_t *_buf, size_t _len, stage1_mode streaming) noexcept {
  this->buf = _buf;
  this->len = _len;
  return haswell::stage1::json_structural_indexer::index<128>(_buf, _len, *this, streaming);
}

simdjson_warn_unused bool implementation::validate_utf8(const char *buf, size_t len) const noexcept {
  return haswell::stage1::generic_validate_utf8(buf,len);
}

simdjson_warn_unused error_code dom_parser_implementation::stage2(dom::document &_doc) noexcept {
  return stage2::tape_builder::parse_document<false>(*this, _doc);
}

simdjson_warn_unused error_code dom_parser_implementation::stage2_next(dom::document &_doc) noexcept {
  return stage2::tape_builder::parse_document<true>(*this, _doc);
}

SIMDJSON_NO_SANITIZE_MEMORY
simdjson_warn_unused uint8_t *dom_parser_implementation::parse_string(const uint8_t *src, uint8_t *dst, bool replacement_char) const noexcept {
  return haswell::stringparsing::parse_string(src, dst, replacement_char);
}

simdjson_warn_unused uint8_t *dom_parser_implementation::parse_wobbly_string(const uint8_t *src, uint8_t *dst) const noexcept {
  return haswell::stringparsing::parse_wobbly_string(src, dst);
}

simdjson_warn_unused error_code dom_parser_implementation::parse(const uint8_t *_buf, size_t _len, dom::document &_doc) noexcept {
  auto error = stage1(_buf, _len, stage1_mode::regular);
  if (error) { return error; }
  return stage2(_doc);
}

//
// The JavaScript lexer, this architecture's build of it.
//
// The lexer BODY is shared - jslex::internal::lexer_impl in
// generic/jslex/js_lexer_impl.h - and only the run-skipping is swapped. That is
// the whole point of the split: there is exactly one copy of the rules deciding
// what a token is, so the fast path cannot drift from the reference. What CAN
// drift is a scanner answering a question wrongly, and tools/jslex-diff exists
// to catch precisely that by running both over the same corpus.
//
// This has external linkage while simd_scanner does not, which is fine:
// instantiating a template with an internal-linkage type is legal, and it keeps
// the scanner out of every other translation unit.
//
error_code jslex_lex(const uint8_t *source, size_t len, std::vector<jslex::token> &out,
                     jslex::report *out_report) noexcept {
  out.clear();
  if (out_report != nullptr) { *out_report = jslex::report{}; }
  if (source == nullptr && len != 0) { return UNEXPECTED_ERROR; }
  out.reserve(len / 4 + 8);
  jslex_impl::lexer_impl<simd_scanner> lexer(source, len, out, out_report);
  lexer.run();
  return SUCCESS;
}

} // namespace SIMDJSON_IMPLEMENTATION
} // namespace simdjson

#include <simdjson/haswell/end.h>

#endif // SIMDJSON_SRC_HASWELL_CPP