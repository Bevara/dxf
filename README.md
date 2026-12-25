# dxf
This filter draws DXF files, text or binary, as a picture seen from above.

The drawing is that of the model space, on a dark background, at most 1600
pixels wide or high; when the model space is empty, the first sheet with
something on it is drawn, on white. Every release from the first ones (AC1003)
to that of 2018 is read.

| | Drawn | Not drawn |
|---|---|---|
| Shapes | lines, polylines with their widths and arcs, circles, arcs, ellipses, splines, helices, points, faces, meshes, construction lines, multilines | solids and regions (their data is ACIS), shapes from .shx files |
| Surfaces | hatches, plain or with a pattern, with their holes; a gradient has the mean of its colours | |
| Texts | single and multiple lines, with their formats, stacks and columns | tabulations and indents of paragraphs; scripts other than Latin, Greek and Cyrillic, drawn as boxes |
| Blocks | nested, repeated, mirrored, clipped, with their attributes | blocks of other files (XREF) |
| Notes | dimensions, tables and leaders, as the program that wrote them drew them | tolerances |
| Objects of other programs | the picture that they carry for those who do not know them | those that carry none |
| Pictures | their frame, what a wipeout hides | what they show: it is in other files |

Colours, line types, layers that are off or frozen and transparency are applied;
line weights are when the file asks to see them. The texts use four fonts, with
the widths of Arial, Times New Roman and Courier New, whatever font the drawing
names. Everything is seen from above: views from another side are not used.

## Requirements

[CMake](https://cmake.org/) is used as a build system. To install it, follow
[Debian build instructions](developing_in_debian.md).

[Emscripten SDK](https://emscripten.org/) is required for building
WebAssembly artifacts. To install it, follow the
[Download and Install](https://emscripten.org/docs/getting_started/downloads.html)
guide:

```bash
cd $OPT

# Get the emsdk repo.
git clone https://github.com/emscripten-core/emsdk.git

# Enter that directory.
cd emsdk

# Download and install the latest SDK tools.
./emsdk install latest

# Make the "latest" SDK "active" for the current user. (writes ~/.emscripten file)
./emsdk activate latest
```

## Building the accessor

```bash
# Setup EMSDK and other environment variables. In practice EMSDK is set to be
# $OPT/emsdk.
source $OPT/emsdk/emsdk_env.sh

# Assuming you are in the root level of the cloned repo :
emcmake cmake .
emmake make
```

Once built, you can use and distribute dxf_1.wasm with your universal tags.

## Documentation

For more details, please visit our documentation at https://bevara.com/documentation/develop/.
