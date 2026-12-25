/*
 *  The substitute fonts (see fonts/make_fonts.py): a drawing names its fonts and
 *  does not carry them. They are under the SIL Open Font License 1.1
 *  (fonts/LICENSE).
 */
#include "dxf.h"

#pragma clang diagnostic ignored "-Wc23-extensions"

const unsigned char dxf_font_sans[] = {
#embed "fonts/sans.ttf"
};
const unsigned char dxf_font_bold[] = {
#embed "fonts/sans-bold.ttf"
};
const unsigned char dxf_font_serif[] = {
#embed "fonts/serif.ttf"
};
const unsigned char dxf_font_mono[] = {
#embed "fonts/mono.ttf"
};
