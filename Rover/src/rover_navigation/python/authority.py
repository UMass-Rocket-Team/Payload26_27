"""D command authority. No velocity limiting, controller, or mission policy.

Commands are accepted once with their original stamp and receipt time.
Control generations fence the trusted internal caller; TwistStamped has no ID.
Terminal acknowledgment plus fresh stopped feedback fences action publishers.
"""

from dataclasses import dataclass
import math

from .reference import validate_evidence


class AuthorityError(ValueError):
    pass


@dataclass(frozen=True)
class Command:
    stamp_ns: int
    frame: str
    linear: tuple
    angular: tuple


@dataclass(frozen=True)
class PendingTrack:
    command: Command
    message: object
    receipt: int
    generation: int
    source: str
    action: tuple
    fence: tuple

    @property
    def deadline(self):
        return self.receipt + 2_000_000


class CommandAuthority:
    SOURCES = ('disarmed', 'manual', 'scripted', 'track', 'spin', 'idle')

    def __init__(self, reference_config, timeout_s, *, track_clock_wait=False, two_tick_wait=False):
        if two_tick_wait and not track_clock_wait:
            raise ValueError('two-tick eligibility requires the track clock experiment')
        self.track_leads = (1_000_000, 2_000_000) if two_tick_wait else (1_000_000,)
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError('positive finite shared command timeout required')
        self.config = reference_config
        self.budget = round(timeout_s * 1e9)
        self.source, self.generation, self.armed = 'disarmed', 0, False
        self.reason = 'startup disarmed'
        self.pending_action = None
        self.fence_ros = self.fence_mono = 0
        self.feedback = self.stationary_since = None
        self.last_ros = self.last_mono = self.clock_advanced = None
        self.last_command = self.lease = None
        self.neutral = False
        self.events = []
        self.rejected_timing = None
        self.track_clock_wait = track_clock_wait
        self.pending_track = None

    def revoke(self, reason, mono):
        self.pending_track = None
        if self.armed or self.reason != reason:
            self.events.append(dict(event='revoke', generation=self.generation,
                                    reason=reason, monotonic_ns=mono))
        self.armed, self.last_command, self.lease = False, None, None
        self.stationary_since, self.neutral = None, False
        self.reason = reason

    def tick(self, ros, mono):
        if (type(ros) is not int or ros <= 0 or type(mono) is not int or mono <= 0):
            self.revoke('invalid clock', mono)
            return
        if self.last_ros is not None and (ros < self.last_ros or mono < self.last_mono):
            self.revoke('clock rewind', mono)
            self.feedback = None
        if self.last_ros is None or ros != self.last_ros:
            self.clock_advanced = mono
        self.last_ros, self.last_mono = ros, mono
        if not self.armed:
            return
        if mono - self.clock_advanced >= self.budget:
            self.revoke('ROS clock stopped advancing', mono)
        elif self.feedback is None or not self._feedback_fresh(ros, mono):
            self.revoke('motion feedback expired', mono)
        elif self.lease is None or mono - self.lease >= self.budget:
            self.revoke('authorization heartbeat expired', mono)
        elif self.last_command is None:
            if mono - self.fence_mono >= self.budget:
                self.revoke('selected source missing', mono)
        elif (mono - self.last_command[1] >= self.budget
              or ros - self.last_command[0] >= self.budget):
            self.revoke('selected source expired', mono)
        if self.pending_track is not None and mono >= self.pending_track.deadline:
            self.revoke('track clock confirmation expired', mono)

    def _generation(self, generation):
        if type(generation) is not int or generation != self.generation:
            raise AuthorityError('stale authority generation')

    def select(self, source, generation, ros, mono):
        self.tick(ros, mono)
        self._generation(generation)
        if source not in self.SOURCES:
            raise AuthorityError('unknown source')
        self.revoke('explicit source transition', mono)
        self.generation += 1
        self.source = source
        self.fence_ros, self.fence_mono = ros, mono
        self.events.append(dict(event='select', source=source, generation=self.generation,
                                ros_ns=ros, monotonic_ns=mono))
        return self.generation

    def _feedback_fresh(self, ros, mono):
        try:
            validate_evidence(self.feedback, self.config, ros, mono)
            return True
        except (ValueError, TypeError, AttributeError):
            return False

    def observe(self, evidence, ros, mono):
        self.tick(ros, mono)
        try:
            validate_evidence(evidence, self.config, ros, mono)
            if self.feedback is not None:
                if (evidence.stamp_ns <= self.feedback.stamp_ns
                        or evidence.receipt_ns <= self.feedback.receipt_ns
                        or evidence.localization_epoch != self.feedback.localization_epoch):
                    raise AuthorityError('motion feedback reset, duplicate or epoch change')
        except (ValueError, TypeError, AttributeError) as exc:
            self.revoke('invalid motion feedback: ' + str(exc), mono)
            self.feedback = None
            return
        self.feedback = evidence
        stopped = (math.hypot(*evidence.linear) <= self.config.stationary_linear_mps
                   and math.hypot(*evidence.angular) <= self.config.stationary_angular_radps)
        if not stopped:
            self.stationary_since = None
        elif evidence.stamp_ns > self.fence_ros and evidence.receipt_ns > self.fence_mono:
            if self.stationary_since is None:
                self.stationary_since = evidence.stamp_ns, evidence.receipt_ns

    def ready_to_arm(self, ros, mono):
        dwell = round(self.config.stationary_dwell_s * 1e9)
        return not (self.source in ('disarmed', 'idle') or self.armed or self.pending_action is not None
                or self.clock_advanced is None or mono-self.clock_advanced >= self.budget
                or self.stationary_since is None or not self._feedback_fresh(ros, mono)
                or self.feedback.stamp_ns - self.stationary_since[0] < dwell
                or self.feedback.receipt_ns - self.stationary_since[1] < dwell
                or (self.source == 'manual' and not self.neutral))

    def arm(self, generation, ros, mono):
        self.tick(ros, mono)
        self._generation(generation)
        if not self.ready_to_arm(ros, mono):
            raise AuthorityError('fresh stopped dwell, terminal acknowledgment and manual neutral required')
        # Explicit arm is the deliberate input after takeover. Held nonzero
        # keyboard traffic cannot establish neutral or implicitly arm.
        self.armed, self.reason, self.lease = True, '', mono
        self.fence_ros, self.fence_mono = ros, mono
        self.last_command = None
        self.events.append(dict(event='arm', source=self.source, generation=generation,
                                ros_ns=ros, monotonic_ns=mono))

    def bind_action(self, generation, action):
        self._generation(generation)
        if (not self.armed or self.source not in ('track', 'spin') or self.pending_action is not None
                or type(action) is not str or not action.strip()):
            raise AuthorityError('one armed action phase required')
        self.pending_action = generation, str(action)

    def terminal(self, generation, action, mono):
        if type(generation) is not int or self.pending_action != (generation, action):
            raise AuthorityError('unmatched terminal action acknowledgment')
        self.pending_action = None
        self.revoke('action terminal acknowledged', mono)

    def heartbeat(self, generation, ros, mono):
        self.tick(ros, mono)
        self._generation(generation)
        if not self.armed:
            raise AuthorityError('explicit re-arm required')
        if self.pending_track is None:
            self.lease = mono

    def receive(self, source, command, ros, mono, *, message=None, receipt=None):
        self.tick(ros, mono)
        if source != self.source or source in ('disarmed', 'idle'):
            return False
        if self.pending_track is not None:
            self.revoke('conflicting selected command during clock wait', mono)
            return False
        if receipt is None:
            receipt = mono
        elif not 0 <= mono - receipt < self.budget:
            self.revoke('expired or future command receipt', mono)
            return False
        return self._evaluate(source, command, ros, mono, receipt, message)

    def confirm(self, pending, ros, mono):
        """Only the current slot may be released, after a local clock update."""
        if pending is None or pending is not self.pending_track:
            return False
        self.tick(ros, mono)
        if self.pending_track is None:
            return False
        if (not self.armed or self.source != pending.source
                or self.generation != pending.generation or self.pending_action != pending.action
                or pending.fence != (self.fence_ros, self.fence_mono)):
            self.revoke('track authority changed during clock wait', mono)
            return False
        if ros < pending.command.stamp_ns:
            return False
        self.pending_track = None
        return self._evaluate(pending.source, pending.command, ros, mono, pending.receipt, pending.message)

    def _evaluate(self, source, command, ros, mono, receipt, message):
        try:
            values = command.linear + command.angular
            if (len(command.linear) != 3 or len(command.angular) != 3
                    or not all(type(v) in (int, float) and math.isfinite(v) for v in values)
                    or any(values[i] != 0 for i in (1, 2, 3, 4))
                    or command.frame != self.config.body_frame
                    or type(command.stamp_ns) is not int or command.stamp_ns <= 0):
                raise AuthorityError('invalid selected command')
        except (TypeError, AttributeError) as exc:
            self.revoke('malformed selected command', mono)
            return False
        except AuthorityError as exc:
            self.revoke(str(exc), mono)
            return False
        if command.stamp_ns <= self.fence_ros or receipt <= self.fence_mono:
            return False  # queued old phase traffic cannot refresh authority
        wait = (self.track_clock_wait and self.armed and source == 'track'
                and self.pending_action is not None and command.stamp_ns - ros in self.track_leads
                and any(values))
        if not wait and not 0 <= ros - command.stamp_ns < self.budget:
            self.rejected_timing = dict(source=source, stamp_ns=command.stamp_ns,
                                        receipt_ros_ns=ros, age_ns=ros-command.stamp_ns)
            self.revoke('expired or future selected command', mono)
            return False
        if not self.armed:
            if self.source == 'manual':
                self.neutral = not any(values)
            return False
        if self.source in ('track', 'spin') and self.pending_action is None:
            self.revoke('no bound action', mono)
            return False
        if self.source == 'spin' and command.linear[0] != 0:
            self.revoke('translation from Spin', mono)
            return False
        if self.source == 'track' and command.linear[0] < 0:
            self.revoke('reverse autonomous translation', mono)
            return False
        if self.last_command is not None and command.stamp_ns <= self.last_command[0]:
            self.revoke('duplicate or regressing selected stamp', mono)
            return False
        if wait:
            self.pending_track = PendingTrack(command, message, receipt, self.generation,
                                              source, self.pending_action,
                                              (self.fence_ros, self.fence_mono))
            return False
        self.last_command = command.stamp_ns, receipt
        return True

    def status(self):
        return dict(source=self.source, generation=self.generation, armed=self.armed,
                    reason=self.reason, pending_action=self.pending_action,
                    rejected_timing=self.rejected_timing,
                    arm_ready=(False if self.last_ros is None else self.ready_to_arm(self.last_ros, self.last_mono)))
