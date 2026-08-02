#!/usr/bin/env python3
import sys
p = sys.argv[1] if len(sys.argv) > 1 else 'src/ttc_node.cpp'
s = open(p).read()
member_anchor = 'double prev_stamp_{0.0}, closing_speed_ema_{0.0};'
if 'loop_count_' not in s:
    s = s.replace(member_anchor, member_anchor +
        '\n  uint64_t loop_count_{0};'
        '\n  std::chrono::steady_clock::time_point loop_t0_{};')
if 'estimation loop rate' not in s:
    block = ('void estimate()\n  {\n'
        '    ++loop_count_;\n'
        '    const auto rnow = std::chrono::steady_clock::now();\n'
        '    if (loop_t0_.time_since_epoch().count() == 0) loop_t0_ = rnow;\n'
        '    const double rel = std::chrono::duration<double>(rnow - loop_t0_).count();\n'
        '    if (rel >= 1.0) {\n'
        '      RCLCPP_INFO(get_logger(), "estimation loop rate: %.1f Hz", loop_count_ / rel);\n'
        '      loop_count_ = 0;\n'
        '      loop_t0_ = rnow;\n'
        '    }\n')
    s = s.replace('void estimate()\n  {', block, 1)
open(p, 'w').write(s)
print("patched:", 'loop_count_' in s and 'estimation loop rate' in s)
