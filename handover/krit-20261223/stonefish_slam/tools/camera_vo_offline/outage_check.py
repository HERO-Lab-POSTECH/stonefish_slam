"""Synthetic check of resolve_with_camera.dvl_outage (no data). usage: outage_check.py <resolve_with_camera.py>"""
import importlib.util, sys, numpy as np
spec = importlib.util.spec_from_file_location('rwc', sys.argv[1]); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
t = np.arange(0, 100, 0.2)
psi = np.full_like(t, np.radians(30))
nav = np.c_[t, 0.4 * t * np.cos(psi), 0.4 * t * np.sin(psi), 0 * t, psi]
o = m.dvl_outage(nav, 20, 30)
print('straight, constant speed: max diff %.2e (expect 0)' % np.abs(o[:, 1:3] - nav[:, 1:3]).max())
v = np.where((t > 30) & (t < 80), 0.2, 0.4)
nav2 = np.c_[t, np.r_[0, np.cumsum(v[1:] * 0.2)], 0 * t, 0 * t, 0 * t]
o2 = m.dvl_outage(nav2, 20, 30)
k = np.searchsorted(t, 50.01)
print('speed drop at 30 s inside a 20-50 s outage: err at outage end %.3f, final %.3f (expect 4.0, 4.0)' % (o2[k, 1] - nav2[k, 1], o2[-1, 1] - nav2[-1, 1]))
psi3 = np.where(t < 40, 0, np.minimum((t - 40) * np.radians(9), np.pi))
nav3 = np.c_[t, np.r_[0, np.cumsum(0.08 * np.cos(psi3[:-1]))], np.r_[0, np.cumsum(0.08 * np.sin(psi3[:-1]))], 0 * t, psi3]
o3 = m.dvl_outage(nav3, 20, 60)
print('constant-speed turn inside the outage: max diff %.2e (expect 0: body velocity held, IMU heading turns it)' % np.abs(o3[:, 1:3] - nav3[:, 1:3]).max())
