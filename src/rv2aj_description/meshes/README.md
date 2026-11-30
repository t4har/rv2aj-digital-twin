# Meshes: credit and terms

The STL files in `visual/` and `collision/` are derived from the GrabCAD community model
**"RV2AJ Mitsubishi robot - assembly model"** by **E. Abedloo** (2014):
https://grabcad.com/library/rv2aj-mitsubishi-robot-assembly-model-1

How they were made from the model's IGES export:
- each robot link (`Link1`–`Link6`) was tessellated with OpenCascade;
- each was moved into its own joint frame (z up, metres);
- `collision/` holds the convex hull of each link.

These files are **not** covered by this repository's MIT licence. They remain subject to the original author's rights and to GrabCAD's terms of use. If you are the author and want them removed, please open an issue.

To use your own geometry instead, replace the STL files and keep the same names and frames. A file's origin is its link's joint, z along the arm at the zero pose.
