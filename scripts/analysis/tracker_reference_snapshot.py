# Distances from the last pose sample taken while the trackers were awake.
import math

# Raw tracking poses, about 19:48.
h = (0.0641, 0.0112, 0.0656)
l = (0.1717, 0.0579, -0.9064)
r = (0.2711, 0.1035, -1.2251)
t_a = (-1.7810, -1.2140, -1.3574)  # LHR-67F62CCE
t_b = (-1.0201, -1.2615, -2.1189)  # LHR-CF70C670


def dist(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


def horiz(a, b):
    return math.sqrt((a[0] - b[0]) ** 2 + (a[2] - b[2]) ** 2)


print("headset to left  %.3f m  horizontal %.3f  dy %.3f" % (dist(h, l), horiz(h, l), l[1] - h[1]))
print("headset to right %.3f m  horizontal %.3f  dy %.3f" % (dist(h, r), horiz(h, r), r[1] - h[1]))
print("left to right    %.3f m" % dist(l, r))
print("tracker to tracker %.3f m  horizontal %.3f  dy %.3f" % (dist(t_a, t_b), horiz(t_a, t_b), t_b[1] - t_a[1]))
print("rift height vs tracker height: headset Y %.3f, tracker Y %.3f and %.3f" % (h[1], t_a[1], t_b[1]))
