# Navigation F · Source-selection readiness

The [original failure](navigation_component_f_cadence_report.md)
returned a rejected selection after 575.78 ms. A second request
was issued for a generation the selector had never accepted.
The recording had no timestamps inside the service, so it cannot
identify where that original delay occurred.

The [executive client](../../Rover/src/rover_navigation/python/executive_ros.py)
now checks the service with a read-only status request before the
first selection. The reply must show the expected generation,
disarmed state, no outstanding action, no fault and a ready map.
The probe expires after 250 ms. Only the read-only check can be
retried, with at least 50 ms between requests. The executive
rechecks freshness at explicit start.

The [executive](../../Rover/src/rover_navigation/python/executive.py)
waits for selection acknowledgement before arming or checking the
path for an obstruction that could trigger another selection.
The 250 ms deadline uses the original steady issue time. Both
the timer and the reply callback enforce it. A late reply cannot
advance the executive, even when the selector's ROS clock was
paused and it accepted the request. The original selector stamp
checks and the post-acknowledgement stationary dwell remain in
force.

## Cold starts

The [diagnostic fixture](../../Rover/artifacts/navigation/f-select-8ERXH49x/test_cold.py)
started new processes for each case. It recorded request dispatch,
selector callback entry, processing, response return and client
receipt on the same monotonic clock. A synthetic obstacle triggered
the first detour decision. Normal starts stopped at the second
selection acknowledgement, before dispatching a motion goal.
The delayed cases inserted 320 ms before selector processing,
before returning a successful reply, or on the first read-only
status query. The delays were injected only in the test wrapper.

Before the change, both delayed selection cases advanced to a
second selection. The service clock had stopped during the injected
delay, so the selector accepted the request. The original client
had no independent response deadline.

Three complete batches passed all 12 cases after adding the
deadline and readiness gate. Each delayed selection stopped in
FAULT after one state-changing request. Delayed status queries
were discarded and a fresh status preceded selection. No moving
command reached either output in these cold-start tests. An
earlier attempt faulted on an evidence gap before issuing any
service request. The failed recording is retained.

One cold start issued 59 status queries before the first map
became available. The final revision added the 50 ms polling
interval. The [controlled tests](../../Rover/tests/navigation/test_executive.py)
verify the deadline boundary, stale readiness, disarmed state,
polling interval and late callbacks without a timer dispatch.

## Final revision

One unmodified cold start exposed a real delay before the first
status callback. The selector entered the callback 1,118.77 ms
after the client sent its request. Four expired probes reached
the selector in a burst at the same ROS time. The executive
discarded their replies. After a fresh ready response, the
first selection took 10.88 ms and the second took 14.09 ms.
This locates the delay before callback entry. The trace cannot
distinguish transport delay from executor scheduling.

Both injected selection delays expired after a single request.
The dispatch-delay response took 335.83 ms and the reply-delay
response took 338.83 ms. A separate cold start passed with a
10.89 ms first selection. The delayed-probe fixture initially
timed out waiting for the obstacle map before starting the
selector. On retry it discarded the late probe and advanced
only on a fresh response. The original failure remains in
`final-cold` and the retry in `probe-retry-1`.

All 349 selected navigation tests passed, including 54 executive
cases. The installed disconnected chain passed expiry, obstacle
cancellation and the eight-action route. All 13 selection responses
in the three runs arrived within 17.54 ms. The route finished with
11.71 mm rejoin error, 12.63 mm endpoint error and a verified stop.
The fixture used 40 Hz action loops and mirror, 10 Hz perception
and a 20 Hz gateway. Production rates remained unchanged.

The [evidence directory](../../Rover/artifacts/navigation/f-select-8ERXH49x/)
contains the source wrappers, request and callback logs, test
recordings and hashes. D and integrated F remain partial. This
experiment used synthetic feedback and no drivetrain. The container
returned to stopped.
