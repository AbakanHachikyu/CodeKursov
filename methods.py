import math


class PursuitMethods:
    @staticmethod
    def pure_pursuit(px, py, tx, ty, vp, dt):
        dx = tx - px
        dy = ty - py
        dist = math.hypot(dx, dy)
        if dist < 1e-6:
            return px, py, dist
        vx = vp * (dx / dist)
        vy = vp * (dy / dist)
        return px + vx * dt, py + vy * dt, dist