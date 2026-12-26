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


class NoPathFoundError(RoutingError):
    """Raised when no valid path can be found for a net."""

    def __init__(self, net_id: int, net_name: str = "", message: str = ""):
        self.net_id = net_id
        self.net_name = net_name
        super().__init__(message or f"No path found for net {net_name or net_id}")


class ObstacleMapError(RoutingError):
    """Raised when obstacle map construction fails."""
    pass


class InputFileError(RoutingError):
    """Raised when input file cannot be read or parsed."""
    pass


class OutputFileError(RoutingError):
    """Raised when output file cannot be written."""
    pass


class LayerError(RoutingError):
    """Raised when layer configuration is invalid."""
    pass


class LayerCostsCountError(ConfigurationError):
    """--layer-costs does not give one value per routing layer. The message
    says which layers and which values, so a CLI prints it as a clean ERROR
    line rather than a traceback (``user_facing``, honoured by cli_banner's
    excepthook); the GUI shows the message as it shows any engine error."""
    user_facing = True


class GridResolutionError(RoutingError):
    """Raised when grid resolution causes issues."""
    pass


class DependencyError(RoutingError):
    """Raised when required Python dependencies are missing."""

    def __init__(self, missing_packages: list, message: str = ""):
        self.missing_packages = missing_packages
        super().__init__(message or f"Missing dependencies: {', '.join(missing_packages)}")


class NetNotFoundError(RoutingError):
    """Raised when specified net patterns match no nets."""

    def __init__(self, patterns: list, message: str = ""):
        self.patterns = patterns
        super().__init__(message or f"No nets match patterns: {', '.join(patterns)}")
