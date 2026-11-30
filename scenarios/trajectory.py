r"""Trapezoidal speed profile along a path of length L.

The speed rises at constant acceleration up to v_max, stays at v_max, and falls back to 0:

  speed
  v_max |    ___________
        |   /           \
      0 |__/             \__  time
          t_a           t_a

s(t) is the distance traveled along the path (m) and s_dot(t) the speed (m/s).
"""


class Trapezoid:
    def __init__(self, length, v_max, acceleration):
        self.length = length
        self.v_max = v_max
        self.acc = acceleration
        self.t_acc = v_max / acceleration          # time to reach v_max
        self.duration = length / v_max + self.t_acc  # total time (assumes v_max is reached)

    def __call__(self, t):
        """(s, s_dot) at time t (before 0: start; after the end: stopped at the end)."""
        a, ta, T = self.acc, self.t_acc, self.duration
        if t <= 0:
            return 0.0, 0.0
        if t < ta:                       # speeding up
            return 0.5 * a * t**2, a * t
        if t < T - ta:                   # constant speed
            return 0.5 * a * ta**2 + self.v_max * (t - ta), self.v_max
        if t < T:                        # slowing down
            return self.length - 0.5 * a * (T - t) ** 2, a * (T - t)
        return self.length, 0.0
