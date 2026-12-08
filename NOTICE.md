# Provenance and third-party material

This project extends the final-project starter code of Udacity's
[`nd0013_cd2693_Exercise_Starter_Code`](https://github.com/udacity/nd0013_cd2693_Exercise_Starter_Code)
(`Lesson_7_Project_Scan_Matching_Localization/c3-project`), obtained as a ZIP
archive. It is not written from scratch.

| Path | Origin | Changes |
|---|---|---|
| `src/helper.h`, `src/helper.cpp` | Starter code | None |
| `src/main.cpp` | Starter `c3-main.cpp` | Substantially extended: localization, scan hand-off, validation, logging, cleanup |
| `scripts/make-libcarla-install.sh`, `scripts/run_carla.sh` | Starter code | None |
| `maps/map.pcd` | Starter code | None |
| `tests/data/carla_scan.pcd` | `scan1.pcd` from the same archive's Lesson 6 ICP alignment exercise | Renamed |
| `third_party/rpclib/` | [rpclib](https://github.com/rpclib/rpclib), as bundled with the starter | Headers and licence only; MIT, see `third_party/rpclib/LICENSE.md` |
| Everything else | Written for this project | |

## Licensing

The supplied archive contains **no licence file** for the Udacity code or point
clouds, so this repository does not declare a licence for them and does not
relicense them. No project-wide `LICENSE` file is included for the same reason.
**Before publishing the repository, check the terms in the upstream repository
and Udacity's terms of use** for redistribution of the starter files and `.pcd`
data. A licence for the newly written files is the author's choice to make.

PCL (BSD-3-Clause), Eigen (MPL-2.0), Boost (BSL-1.0), GoogleTest (BSD-3-Clause)
and CARLA (MIT) are dependencies and are not redistributed here.
