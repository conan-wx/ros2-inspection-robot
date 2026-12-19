"""试验行人的预设运动；该模块只供世界与复核使用。"""
CASES = ("walk_clear", "walk_return", "walk_stay", "walk_park")
# 仅供世界与独立复算使用。时刻 s，横向位移 m，相对 junction 的 walker_origin。
MOTION = {
    "walk_clear": ((0.0, -.8), (1.5, 0.), (4.2, 0.), (6.2, 2.)),
    "walk_park": ((0.0, -.8), (1.5, 0.), (4.2, 0.), (6.2, 2.)),
    "walk_return": ((0.0, -.8), (1.5, 0.), (4.2, 0.), (4.7, .5),
                    (4.8, .5), (5.3, 0.), (6.5, 0.), (8.5, 2.)),
    "walk_stay": ((0.0, -.8), (1.5, 0.)),
}


def walker_xy(t, case, scene):
    if "walker_origin" not in scene:
        raise ValueError("行人折返工况仅定义在 junction 地图")
    x, y = scene["walker_origin"]
    keys = MOTION[case]
    d = keys[-1][1]
    for (lo, a), (hi, b) in zip(keys,keys[1:]):
        if t < hi:
            d = a + max(0., (t-lo)/(hi-lo))*(b-a)
            break
    # 走出首段通道后沿过道向南离开；park 留在 (5,3)，专门保留回程再次遇人的反例。
    south = min(2.4, max(0., t-keys[-1][0])) if case in ("walk_clear","walk_return") else 0.
    return (x + d, y - south)


