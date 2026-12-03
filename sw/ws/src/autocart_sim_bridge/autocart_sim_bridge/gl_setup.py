"""Headless GL selection. Must run BEFORE the first `import mujoco` (MuJoCo reads MUJOCO_GL at import time)."""
import os
import sys


def setup_headless_gl(enable=True):
    """gpu-4090: NVIDIA EGL through the default display via ~/autocart/mjgl.py (ENV.md; the process also needs
    LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu, set by the launch file). Elsewhere: MUJOCO_GL=egl unless set."""
    if not enable:
        return 'disabled'
    os.environ.setdefault('MUJOCO_GL', 'egl')
    os.environ.setdefault('PYOPENGL_PLATFORM', os.environ['MUJOCO_GL'])
    path = os.path.expanduser(os.environ.get('AUTOCART_MJGL_DIR', '~/autocart'))
    if os.path.exists(os.path.join(path, 'mjgl.py')):
        if path not in sys.path:
            sys.path.insert(0, path)
        try:
            import mjgl  # noqa: F401
            return 'mjgl (EGL default display)'
        except Exception as e:  # noqa: BLE001
            return 'mjgl failed: %r' % (e,)
    return 'MUJOCO_GL=%s' % os.environ['MUJOCO_GL']
