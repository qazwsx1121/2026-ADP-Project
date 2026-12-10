"""Generate an isolated residual driver from the archived PF baseline."""
from pathlib import Path


def generate(baseline, destination, clearance_gate=False):
    source = Path(baseline).read_text()
    edits = {
        "from nav_msgs.msg import": "from std_msgs.msg import Float32MultiArray\nfrom geometry_msgs.msg import TwistStamped\nfrom nav_msgs.msg import",
        "        self.speed = speed": """        self.speed = speed
        self.residual_time = -math.inf
        self.speed_delta = 0.
        self.residual_enabled = False
        self.residual_report = self.create_publisher(Float32MultiArray, '/residual/reference', 5)
        self.create_subscription(TwistStamped, '/residual/action', self.on_residual, 5)""",
        "    def on_map(self, msg):": """    def on_residual(self, msg):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if not -.02 <= age <= .25 or not math.isfinite(msg.twist.linear.x):
            return
        self.residual_enabled = msg.twist.linear.y > .5
        self.speed_delta = float(np.clip(msg.twist.linear.x, -.20, .20))
        self.residual_time = time.monotonic()

    def on_map(self, msg):""",
        """            cruise = min(self.speed, math.sqrt(np.min(corner_speed_sq + 2. * braking * braking_room)),
                         math.sqrt(np.min(clearance_bound_sq)))""": """            curve = math.sqrt(np.min(corner_speed_sq + 2. * braking * braking_room))
            clearance_limit = math.sqrt(np.min(clearance_bound_sq))
            baseline = min(self.speed, curve, clearance_limit)
            delta = self.speed_delta if self.residual_enabled and time.monotonic() - self.residual_time <= .35 else 0.
            cruise = max(0., min(self.speed, clearance_limit, baseline + delta))
            if i == 0:
                report = Float32MultiArray()
                report.data = [float(baseline), float(delta), float(cruise - baseline)]
                self.residual_report.publish(report)""",
        '        if reason == "PP execution arc blocked":': """        cmd.header.stamp = self.get_clock().now().to_msg()
        if reason == "PP execution arc blocked":""",
        "        if not self.path or time.monotonic()": """        if not planner.residual_enabled or time.monotonic() - planner.residual_time > .35:
            self.stop("residual supervisor stopped or stale")
            return
        if not self.path or time.monotonic()""",
    }
    for before, after in edits.items():
        if source.count(before) != 1:
            raise ValueError(f"Baseline changed at {before!r}")
        source = source.replace(before, after)
    if clearance_gate:
        marker = "        clearance_speed = "
        start = source.index(marker)
        source = source[:start] + """        current_clearance = float(self.footprint_clearance(x, y, yaw))
        prospective_clearance = min(current_clearance, float(clearance.min()))
        positive_scale = float(np.clip((prospective_clearance - .35) / .25, 0., 1.))
        if corridor is not None:
            positive_scale = 0.
""" + source[start:]
        before = "            cruise = max(0., min(self.speed, clearance_limit, baseline + delta))"
        after = """            gated_delta = min(delta, 0.) + positive_scale * max(delta, 0.)
            cruise = max(0., min(self.speed, clearance_limit, baseline + gated_delta))"""
        if source.count(before) != 1:
            raise ValueError("Residual speed integration changed")
        source = source.replace(before, after)
    compile(source, str(destination), "exec")
    Path(destination).write_text(source)
