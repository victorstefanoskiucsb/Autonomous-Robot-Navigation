# Replace this file with your completed sensor_processor.py from Challenge 3.
from ucsb_xrp import Measurements, elapsed_time_s
from ucsb_xrp.student_api import SensorProcessorBase
from math import pi


class SensorProcessor(SensorProcessorBase):
    def reset(self, raw):
        # Task: establish the encoder and time origins for this run.
        # Store raw.time_ms, raw.left_encoder_count and raw.right_encoder_count.
        # Return Measurements with zero wheel travel, speed and dt_s.
        # Copy raw.range_mm, raw.button_pressed and raw.reflectance unchanged.
        self.initial_raw = raw
        self.previous_raw = raw
        self.left_speed_mm_s = 0.0
        self.right_speed_mm_s = 0.0
        self.left_speed_estimate = 0.0
        self.right_speed_estimate = 0.0
        return Measurements(
            time_ms=raw.time_ms,
            dt_s=0.0,
            left_position_mm=0.0,
            right_position_mm=0.0,
            left_increment_mm=0.0,
            right_increment_mm=0.0,
            left_speed_mm_s=0.0,
            right_speed_mm_s=0.0,
            range_mm=raw.range_mm,
            button_pressed=raw.button_pressed,
            reflectance=raw.reflectance,
        )

        raise NotImplementedError("Complete SensorProcessor.reset")

    def update(self, raw):
        # Task: convert encoder counts and timestamps to wheel travel and speed.
        # Convert counts to mm using self.config.wheel_diameter_mm and
        # self.config.encoder_counts_per_revolution. Apply left_encoder_sign
        # and right_encoder_sign from self.config so forward travel is positive.
        # Calculate dt_s with elapsed_time_s(); retain your tested speed estimator.
        # Return Measurements with unsmoothed wheel increments for odometry.
        # Copy raw.range_mm, raw.button_pressed and raw.reflectance unchanged.
                # left wheel travel calculator
        wheelTravelConversion = (pi*self.config.wheel_diameter_mm / self.config.encoder_counts_per_revolution);
        leftInitWheelTravel = wheelTravelConversion * self.config.left_encoder_sign * (raw.left_encoder_count - self.initial_raw.left_encoder_count)
        rightInitWheelTravel = wheelTravelConversion * self.config.right_encoder_sign * (raw.right_encoder_count - self.initial_raw.right_encoder_count)

        leftWheelTravel = wheelTravelConversion * self.config.left_encoder_sign * (raw.left_encoder_count - self.previous_raw.left_encoder_count)
        rightWheelTravel = wheelTravelConversion * self.config.right_encoder_sign * (raw.right_encoder_count - self.previous_raw.right_encoder_count)

        dt_s = elapsed_time_s(raw.time_ms , self.previous_raw.time_ms)
        if dt_s > 0 :
            filteredDt = ( dt_s / ((self.config.wheel_speed_filter_time_constant_ms/1000) + dt_s) )
            leftWheelSpeed = leftWheelTravel / dt_s
            rightWheelSpeed = rightWheelTravel / dt_s

            self.left_speed_estimate += filteredDt * (leftWheelSpeed - self.left_speed_estimate)
            self.right_speed_estimate += filteredDt * (rightWheelSpeed - self.right_speed_estimate)
        else:
            dt_s = 0.0;
            self.left_speed_mm_s = self.left_speed_estimate
            self.right_speed_mm_s = self.right_speed_estimate
        
        self.previous_raw = raw;

        return Measurements(
            time_ms = raw.time_ms,
            dt_s = dt_s,
            left_position_mm = leftInitWheelTravel,
            right_position_mm= rightInitWheelTravel,
            left_increment_mm= leftWheelTravel,
            right_increment_mm= rightWheelTravel,
            left_speed_mm_s= self.left_speed_estimate,
            right_speed_mm_s= self.right_speed_estimate,
            range_mm=raw.range_mm,
            button_pressed=raw.button_pressed,
            reflectance=raw.reflectance,
        )
        raise NotImplementedError("Complete SensorProcessor.update")

    def estimate_range(self, samples, minimum_usable):
        # Assigned in Challenge 5; no implementation is needed here.
        raise NotImplementedError("Complete SensorProcessor.estimate_range in Challenge 5")


