# Experimental slow-travel lateral velocity

These two patches apply in order to a **separate copy** of the reviewed
0001–0008 validation source. The normal patch helper does not select them.
Keep the vendor checkout intact. From the Rover workspace, with `src_copy`
pointing at the fresh copy of point_lio, apply the patches before building.

```bash
git -C "$src_copy" apply --check "$PWD/patches/point_lio/optional/0009-use-qualified-lateral-scan-motion.patch"
git -C "$src_copy" apply "$PWD/patches/point_lio/optional/0009-use-qualified-lateral-scan-motion.patch"
git -C "$src_copy" apply --check "$PWD/patches/point_lio/optional/0010-confirm-validation-executor-exit.patch"
git -C "$src_copy" apply "$PWD/patches/point_lio/optional/0010-confirm-validation-executor-exit.patch"
```

Build the isolated point_lio target with `-DROVER_SCAN_LATERAL=ON` and
run the existing simulation-only wheel-aid fixture. Default builds omit
the lateral update. Disabling wheel aid disables both observations.
Use `-DROVER_POINTLIO_TEST_SOURCE="$src_copy" -DROVER_TEST_SCAN_LATERAL=ON`
when building the isolated rover_localization tests.

0009 preserves the scalar wheel measurement and adds the measured signed
body y velocity from the existing independent scan registration on qualified
forward intervals with low gyro and wheel yaw rates. The estimator uses
the existing covariance intersection, motion vetoes, measurement uncertainty
and bounds. Its additional journal fields on update rows are `has_lateral`
and `lateral_mps`. The latter is meaningful only with the former set.
The scan provides a mean velocity over an interval expressed in the end
body frame. It may miss rapid motion changes. The uncertainty floor and
geometry evidence are specific to this simulated scene.

0010 handles executor cancellation racing immediate teardown of short-lived
validation nodes. It waits for thread exit and renews cancellation during
shutdown only. This does not change the running executor's spin loop.
