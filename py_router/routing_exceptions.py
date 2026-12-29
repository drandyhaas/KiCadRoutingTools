"""
Routing Exceptions

Exception classes for routing operations, allowing the router to report
errors through exceptions instead of sys.exit() calls.
"""
from __future__ import annotations


class RoutingError(Exception):
    """Base exception for all routing errors."""
    pass


class RoutingCancelled(BaseException):
    """The user cancelled the run: raised where the engine reports its progress
    (progress_stages.a_run) and caught by the front that asked for the run,
    which throws it away. No RoutingError, nor any Exception: a run is full of
    passes that go on without a step that failed, and a cancelled one is not to
    go on."""


class ConfigurationError(RoutingError):
    """Raised when the routing configuration is invalid."""
    pass


class LayerCostsCountError(ConfigurationError):
    """--layer-costs does not give one value per routing layer. The message
    says which layers and which values, so a CLI prints it as a clean ERROR
    line rather than a traceback (``user_facing``, honoured by cli_banner's
    excepthook); the GUI shows the message as it shows any engine error."""
    user_facing = True


class NetNotFoundError(RoutingError):
    """Raised when specified net patterns match no nets."""

    def __init__(self, patterns: list, message: str = ""):
        self.patterns = patterns
        super().__init__(message or f"No nets match patterns: {', '.join(patterns)}")
