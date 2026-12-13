"""DB21M Duckiebot."""

from duckietown_messages.actuators import CarLights, DifferentialPWM
from duckietown_messages.colors.rgba import RGBA
from duckietown_messages.geometry_3d import Transformation
from duckietown_messages.simulation import (
    CameraExposure,
    EgoLedProfile,
    SunDirection,
    VehicleDynamics,
    WorldEntityOutput,
)
from duckietown_messages.standard import Boolean, Header

from duckietown.sdk.middleware.base import (
    CameraDriver,
    InertialMeasurementUnit,
    LEDsDriver,
    MotorsDriver,
    TimeOfFlightDriver,
    WheelEncoderDriver,
)
from duckietown.sdk.robots.duckiebot.generic import GenericDuckiebot


class DB21M(GenericDuckiebot):
    """DB21M Duckiebot.

    This class represents the DB21M model of Duckiebot, extending the
    GenericDuckiebot base class.
    """

    @staticmethod
    def _make_rgba(
        header: Header,
        rgba: tuple[float, float, float, float],
    ) -> RGBA:
        return RGBA(
            header=header,
            r=rgba[0],
            g=rgba[1],
            b=rgba[2],
            a=rgba[3],
        )

    def _set_car_lights(
        self,
        header: Header,
        front_left_rgba: tuple[float, float, float, float] | None,
        front_right_rgba: tuple[float, float, float, float] | None,
        back_left_rgba: tuple[float, float, float, float] | None,
        back_right_rgba: tuple[float, float, float, float] | None,
    ) -> CarLights | None:
        if (
            front_left_rgba is not None
            or front_right_rgba is not None
            or back_left_rgba is not None
            or back_right_rgba is not None
        ):
            if (
                front_left_rgba is None
                or front_right_rgba is None
                or back_left_rgba is None
                or back_right_rgba is None
            ):
                message = "If any light color is set, all must be set."
                raise ValueError(message)
            return CarLights(
                header=header,
                front_left=self._make_rgba(header, front_left_rgba),
                front_right=self._make_rgba(header, front_right_rgba),
                back_left=self._make_rgba(header, back_left_rgba),
                back_right=self._make_rgba(header, back_right_rgba),
            )
        return None

    def _set_differential_pwm(
        self,
        header: Header,
        left_pwm: float | None,
        right_pwm: float | None,
    ) -> DifferentialPWM | None:
        if left_pwm is not None:
            if right_pwm is None:
                message = "If 'left_pwm' is set, 'right_pwm' must be set too."
                raise ValueError(message)
            return DifferentialPWM(
                header=header,
                left=left_pwm,
                right=right_pwm,
            )
        if right_pwm is not None:
            message = "If 'right_pwm' is set, 'left_pwm' must be set too."
            raise ValueError(message)
        return None

    def _set_state_reset_flag(
        self,
        header: Header,
        *,
        reset_state: bool | None,
    ) -> Boolean | None:
        if reset_state is not None:
            return Boolean(
                header=header,
                data=reset_state,
            )
        return None

    def make_world_entity_output(  # noqa: PLR0913
        self,
        left_pwm: float | None = None,
        right_pwm: float | None = None,
        front_left_rgba: tuple[float, float, float, float] | None = None,
        front_right_rgba: tuple[float, float, float, float] | None = None,
        back_left_rgba: tuple[float, float, float, float] | None = None,
        back_right_rgba: tuple[float, float, float, float] | None = None,
        *,
        reset_state: bool | None = None,
        reset_pose: Transformation | None = None,
        reset_camera_exposure: CameraExposure | None = None,
        reset_sun_direction: SunDirection | None = None,
        reset_ego_leds: EgoLedProfile | None = None,
        reset_vehicle_dynamics: VehicleDynamics | None = None,
    ) -> WorldEntityOutput:
        """Build this Duckiebot's per-entity gym actuator payload.

        Args:
            left_pwm: Left wheel command.
            right_pwm: Right wheel command.
            front_left_rgba: Front left light colour.
            front_right_rgba: Front right light colour.
            back_left_rgba: Back left light colour.
            back_right_rgba: Back right light colour.
            reset_state: Reset the robot (to its initial pose, or to
                ``reset_pose``).
            reset_pose: Where the reset puts the robot, in the frame
                and convention of the pose the engine reports (needs
                ``reset_state=True``).
            reset_camera_exposure: Per-camera exposure offset for a Gym
                reset (needs ``reset_state=True``).
            reset_sun_direction: Environment sun direction for a Gym
                reset (needs ``reset_state=True``).
            reset_ego_leds: Authored lamp multipliers for a Gym reset
                (requires a reset and no separate light commands).
            reset_vehicle_dynamics: Motor settings for a Gym reset
                (needs ``reset_state=True``).

        Raises:
            ValueError: If reset settings are given without
                ``reset_state=True``.

        Returns:
            WorldEntityOutput: The payload.

        """
        if reset_pose is not None and reset_state is not True:
            message = "'reset_pose' needs 'reset_state=True'."
            raise ValueError(message)
        if reset_camera_exposure is not None and reset_state is not True:
            message = "'reset_camera_exposure' needs 'reset_state=True'."
            raise ValueError(message)
        if reset_sun_direction is not None and reset_state is not True:
            message = "'reset_sun_direction' needs 'reset_state=True'."
            raise ValueError(message)
        if reset_ego_leds is not None and reset_state is not True:
            message = "'reset_ego_leds' needs 'reset_state=True'."
            raise ValueError(message)
        if reset_vehicle_dynamics is not None and reset_state is not True:
            message = "'reset_vehicle_dynamics' needs 'reset_state=True'."
            raise ValueError(message)
        header = Header()
        differential_pwm = self._set_differential_pwm(
            header,
            left_pwm,
            right_pwm,
        )
        car_lights = self._set_car_lights(
            header,
            front_left_rgba,
            front_right_rgba,
            back_left_rgba,
            back_right_rgba,
        )
        if reset_ego_leds is not None and car_lights is not None:
            message = "'reset_ego_leds' cannot include direct light commands."
            raise ValueError(message)
        state_reset_flag = self._set_state_reset_flag(
            header,
            reset_state=reset_state,
        )
        return WorldEntityOutput(
            differential_pwm=differential_pwm,
            car_lights=car_lights,
            state_reset_flag=state_reset_flag,
            state_reset_pose=reset_pose,
            state_reset_camera_exposure=reset_camera_exposure,
            state_reset_sun_direction=reset_sun_direction,
            state_reset_ego_leds=reset_ego_leds,
            state_reset_vehicle_dynamics=reset_vehicle_dynamics,
        )

    @property
    def camera(self) -> CameraDriver:
        """Return the front center camera component.

        Returns:
            Camera: The front center camera component.

        """
        return self._camera("front_center")

    @property
    def inertial_measurement_unit(self) -> InertialMeasurementUnit:
        """Return the inertial measurement unit component.

        Returns:
            InertialMeasurementUnit: The inertial measurement unit
            component.

        """
        return self._inertial_measurement_unit("base")

    @property
    def left_wheel_encoder(self) -> WheelEncoderDriver:
        """Return the left wheel encoder component.

        Returns:
            WheelEncoder: The left wheel encoder component.

        """
        return self._wheel_encoder("left")

    @property
    def lights(self) -> LEDsDriver:
        """Return the lights component.

        Returns:
            Lights: The lights component.

        """
        return self._lights("base")

    @property
    def motors(self) -> MotorsDriver:
        """Return the motors component.

        Returns:
            Motors: The motors component.

        """
        return self._motors("base")

    @property
    def right_wheel_encoder(self) -> WheelEncoderDriver:
        """Return the right wheel encoder component.

        Returns:
            WheelEncoder: The right wheel encoder component.

        """
        return self._wheel_encoder("right")

    def start(self) -> None:
        """Start all the components of the Duckiebot."""
        if not self._gym_mode:
            self.camera.start()
            self.left_wheel_encoder.start()
            self.right_wheel_encoder.start()
            self.time_of_flight_sensor.start()
            self.inertial_measurement_unit.start()
            self.motors.start()
            self.lights.start()
        super().start()

    def stop(self) -> None:
        """Stop all the components of the Duckiebot."""
        if not self._gym_mode:
            self.camera.stop()
            self.left_wheel_encoder.stop()
            self.right_wheel_encoder.stop()
            self.time_of_flight_sensor.stop()
            self.inertial_measurement_unit.stop()
            self.motors.stop()
            self.lights.stop()
        super().stop()

    @property
    def time_of_flight_sensor(self) -> TimeOfFlightDriver:
        """Return the time-of-flight sensor component.

        Returns:
            TimeOfFlightSensor: The time-of-flight sensor component.

        """
        return self._time_of_flight_sensor("front_center")
