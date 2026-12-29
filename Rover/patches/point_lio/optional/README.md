# Experimental slow-travel lateral velocity and rest balance

These patches apply in order to a **separate copy** of the reviewed
0001–0008 validation source. The normal patch helper does not select them.
Keep the vendor checkout intact. From the Rover workspace, with `src_copy`
pointing at the fresh copy of point_lio, apply the patches before building.

```bash
git -C "$src_copy" apply --check "$PWD/patches/point_lio/optional/0009-use-qualified-lateral-scan-motion.patch"
git -C "$src_copy" apply "$PWD/patches/point_lio/optional/0009-use-qualified-lateral-scan-motion.patch"
git -C "$src_copy" apply --check "$PWD/patches/point_lio/optional/0010-confirm-validation-executor-exit.patch"
git -C "$src_copy" apply "$PWD/patches/point_lio/optional/0010-confirm-validation-executor-exit.patch"
# Stop here to reproduce R/v2. Include the following for R/v3.
git -C "$src_copy" apply --check "$PWD/patches/point_lio/optional/0011-balance-specific-force-at-qualified-rest.patch"
git -C "$src_copy" apply "$PWD/patches/point_lio/optional/0011-balance-specific-force-at-qualified-rest.patch"
# Stop here for R/v3. Include the following for R/v4.
git -C "$src_copy" apply --check "$PWD/patches/point_lio/optional/0012-condition-balance-on-static-scan-evidence.patch"
git -C "$src_copy" apply "$PWD/patches/point_lio/optional/0012-condition-balance-on-static-scan-evidence.patch"
# Stop here for R/v4. Include the following for R/v5.
git -C "$src_copy" apply --check "$PWD/patches/point_lio/optional/0013-account-for-repeated-static-geometry.patch"
git -C "$src_copy" apply "$PWD/patches/point_lio/optional/0013-account-for-repeated-static-geometry.patch"
```

Build the isolated point_lio target with `-DROVER_SCAN_LATERAL=ON` and
run the existing simulation-only wheel-aid fixture. Default builds omit
the lateral and balance updates. Disabling wheel aid disables all wheel observations.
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

0011 uses the same opt-in build flag. It adds a stationary force residual
only after the original wheel, gyro and independent registration gates
confirm rest. The 1 kHz acceleration samples must span the entire interval
without gaps or braking transients. This is specific to the zero-lever-arm,
unit-acceleration-scale simulation profile. The mean measured specific
force, bias and rotated gravity predict a velocity change over the dwell.
The joint update corrects this combination without assuming a particular
pitch, gravity direction or accelerometer bias. In wheel-aid.csv, positive
`balance_ns` identifies this measurement. Check the reason for filter
rejection before treating a row as applied. The pre/post acceleration
components are in IMU coordinates.

0012 distinguishes a simulated static interval with an exact identity
fit and zero RMS. It also requires zero measured scan velocity and limits
integrated acceleration variation plus gravity sweep to the existing
rest-speed bound. Only then does the balance measurement use that bound
as its endpoint uncertainty. The absolute velocity uncertainty is unchanged.
The `repeat_scan` field identifies this case. This model assumes a
noise-free simulated sensor and is unsuitable for hardware calibration.

0013 uses the existing covariance-intersection prior weight when static
scan geometry repeats exactly after an applied 0012 observation. It
combines the predicted prior and the usual linearized scan posterior.
The scan information term has weight `1 - prior_weight` in that case.
The filter still processes every scan. A `map_ci` event records this
choice and its weight in the speed column. Fresh wheel coverage and
uninterrupted quiet IMU evidence can veto the change. This check never
provides a new velocity observation. Changed points, a missing link,
lost support or an expired window restore normal scan information.
