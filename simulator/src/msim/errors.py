"""Errors the command line reports as one line, without a traceback."""


class StartupError(RuntimeError):
    """The server cannot start for a reason outside the code: no OpenGL context for the camera, or the port is taken."""
