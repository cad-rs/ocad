# Third-party notices

Parts of this repository are adapted from the projects below. Each adapted file
names its source in its header.

## springrep

- Source: https://github.com/springcraft-ai/springrep, commit
  `701a81715b666a9ba2c40cef1ce7b8176f749517`
- Licence: MIT OR Apache-2.0, used under MIT
- Adapted: `src/edit/delete.rs` (closing the gap that deleted faces leave) in
  `crates/ocad-modeling/src/delete.rs`; `src/blend/shaped/corner.rs` and the
  section weights of `src/blend/shaped.rs` (the curvature-continuous set-back
  corner) in `crates/ocad-modeling/src/blend/smooth_corner.rs`;
  `src/boolean/csi.rs` (a line against a spline surface) and the Bézier patch of
  `src/geom/nurbs.rs` in `crates/ocad-topoalgo/src/pierce.rs`; the insertion
  order of `src/mesh/face.rs` in `crates/ocad-tess/src/scatter.rs`;
  `src/boolean/same.rs` (whether two solids are one) in
  `crates/ocad-modeling/src/same_solid.rs`

```text
MIT License

Copyright (c) 2026 Springcraft, Inc.

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```
