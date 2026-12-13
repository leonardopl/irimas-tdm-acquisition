# irimas-core v1

The three IRIMAS programs vendor this C++11 source tree at `third_party/irimas-core`.
Build the scan implementation with `-Iinclude`. The headers use the standard library,
with one exception. The frame codec needs the libjxl C API. Scalar optics includes
scientific numerics and has no GUI or device dependency. Scan dispatch, random polar
sampling, configuration parsing and hardware access stay in their consumers.

Run `make check-cxx11 CORE_JXL_REQUIRED=1` and `make test CORE_JXL_REQUIRED=1`
before a release. The latter also links and runs the standalone tests in a temporary
directory. Reconstruction can omit the variable and skip just the codec probe when
libjxl is unavailable.

## Provenance

* qwlsi-gui 4c2fdbbb7ea177c5bce2d0f159093a344c907d5a supplied scalar optics,
  settle policy, scan source and declarations, and the fixture directory layout.
* irimas-tdm-acquisition 96d6ac293f589f325417c619953c0e774af17cba and the GUI
  shared the protocol, timing and codec headers and eight CSVs.
* irimas-tdm-reconstruction 197104e89d3559cde74828e988addb908188b355 and the GUI
  shared scientific numerics, off-axis optics and reconstruction options.

Historical copy instructions in unchanged headers describe those sources.
The six common generators matched both baselines bit for bit with GCC 15.2 on
Linux in 126 cases (15,299 coordinate pairs). They include 40 and 400 frames,
the three FERMAT rig settings and small and strided scans. All three regenerated
CSVs matched byte for byte. Preserve evaluation order and the centre-first mapping.
An empty plan waits 100 ms. A known centre alone waits 5 ms.

## Local releases

Edit here first. To deliberately regenerate FERMAT data, run acquisition's
`bin/test_scan_schedule --write-fermat-fixture BASE ROTATED STRIDED` with three
fresh temporary paths, review the diffs and copy accepted files into this repository
only. Consumer fixture paths are symlinks. Never write through them.

Increment IRIMAS_CORE_VERSION for shared API releases. It is advisory and independent
of scientific revision 33, session protocol 5, timing rules 4 and the recheck threshold 3.
It does not change dataset formats. Record exact commit and tree IDs for each release.
After review, commit on local main and tag an immutable release. Run the initial import
or a later update from each consumer with a clean worktree and a local absolute C path.

```sh
P=third_party/irimas-core
git subtree add --prefix="$P" "$C" core-v1
# For a later release
git subtree pull --prefix="$P" "$C" core-v2
git merge-base --is-ancestor "$(git -C "$C" rev-parse core-v2^{commit})" HEAD
test "$(git rev-parse HEAD:$P)" = "$(git -C "$C" rev-parse core-v2^{tree})"
make test-irimas-core
make check-shared SHARED_REQUIRED=1
```

Keep full history. A local clone of any consumer contains the imported commit
and can restore the canonical tree at that pin. No remote is required.
