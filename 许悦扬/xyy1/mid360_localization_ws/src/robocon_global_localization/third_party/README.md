# Upstream sources

`3d_bbs`: [KOKIAOKI/3d_bbs](https://github.com/KOKIAOKI/3d_bbs), revision
`41529a34a2fb9618b5ff560fb3c2363f1615666d`, MIT license retained.
Only the CPU branch and its required headers are included. Changes:

- Use unsigned voxel hash arithmetic to avoid signed integer overflow.
- Use the standard library hash instead of adding Boost for integer vectors.
- Use `steady_clock` for time limits and a portable pi expression.
- Retain distinct high-score pose regions for GICP ambiguity checking. Regions
  within five percentage points of the best voxel score are considered. Nearby
  poses are grouped using the existing fine-registration basin. More than 16
  candidate regions gives an ambiguous result rather than an arbitrary pose.

