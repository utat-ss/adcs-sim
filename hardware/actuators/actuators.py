# Virtual actuator models for use as hardware stubs in simulation

from pathlib import Path
from abc import ABC, abstractmethod
import numpy as np
import json

class VirtualActuator(ABC):
    def __init__(self, cfg_file: Path):
        # common fields
        self.cfg_file = cfg_file
        self.model: str = ""

    def load_cfg(self):
        """
        Optional shared helper for standardizez config loading (?)
        """
        raise NotImplementedError("Each sensor can override this if needed")

    @abstractmethod
    def command(input: np.ndarray):
        """
        Every actuator must implement its own command function.
        Output format is sensor-specific.
        """

class VirtualCMG(VirtualActuator):
    """
    Generic virtual Control Moment Gyroscope model for use in simulation
    """
    def __init__(self, cfg_file: Path):
        super().__init__(cfg_file)

        self.model: str = "Generic CMG"  # Model name
        self.max_gimbal_rate_rad_s: float = 0.0  # Maximum gimbal rate [rad/s]
        self.tau_s: float = 0.0  # Gimbal time constant [s]

        self._load_cfg(cfg_file)

    def _load_cfg(self, cfg_file: Path):
        """
        Populate CMG parameters using a configuration file.

        Arguments:
        cfg_file:   (Path) Path to the configuration file for the CMG model to be used.

        Returns:
        None
        """

        cfg_file = Path(cfg_file)
        if not cfg_file.exists():
            raise FileNotFoundError(f"CMG config file not found: {cfg_file}")
        with open(cfg_file, 'r') as f:
            cfg = json.load(f)
        self.model = cfg.get("model", self.model)
        self.max_gimbal_rate_rad_s = float(cfg["max_gimbal_rate_rad_s"])
        self.tau_s = float(cfg["tau_s"])
        
    def command(self, target_gimbal_rate: float, state: np.ndarray) -> np.ndarray:
        """
        Relates a target gimbal rate to a true gimbal rate via the dynamical equations
        of the CMG (first-order motor response + saturation limits).

        Physical Model:
        The gimbal motor is modeled as a first-order system with a time constant tau_s:

            d(angle)/dt = rate
            d(rate)/dt  = (target_rate - rate) / tau_s

        The true gimbal rate moves toward the target rate at a rate proportional to
        how far off it currently is, so it approaches the target exponentially instead of
        jumping to it instantly. The commanded rate is clipped to max_gimbal_rate_rad_s,
        which is the maximum gimbal rate of the CMG, so a rate that starts within the
        limit is never driven beyond it. Integration is left to the caller's ODE solver.

        Arguments:
        target_gimbal_rate: (float) Commanded target gimbal rate [rad/s]
        state:              (np.ndarray) Current [gimbal_angle, gimbal_rate] [rad, rad/s]

        Returns:
        np.ndarray: Time derivative of the state, [gimbal_rate, gimbal_accel] [rad/s, rad/s^2]
        """

        _, gimbal_rate = state

        target_gimbal_rate = np.clip(target_gimbal_rate, -self.max_gimbal_rate_rad_s, self.max_gimbal_rate_rad_s)

        # First-order response of the gimbal rate to the commanded rate
        gimbal_accel = (target_gimbal_rate - gimbal_rate) / self.tau_s

        return np.array([gimbal_rate, gimbal_accel])

    
class VirtualRWL(VirtualActuator):
    """
    Generic virtual Reaction Wheel model for use in simulation
    """
    def __init__(self, cfg_file: Path):
        self.model: str = "Generic RWL"

    def _load_cfg(self, cfg_file: Path):
        """
        Populate RWL parameters using a configuration file.

        Arguments:
        cfg_file:   (Path) Path to the configuration file for the RWL model to be used.

        Returns:
        None
        """
        # TODO: Config file format
        with open(cfg_file, 'r') as f:
            raise NotImplementedError()
    
    def command(self, input: np.ndarray) -> np.ndarray:
        """
        """


class VirtualMTQ(VirtualActuator):
    """
    Generic magnetorquer class.
    """

    def command(self, input: np.ndarray) -> np.ndarray:
        """Input current, output magnetic field / torque vector in sensor frame"""


