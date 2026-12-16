"""종방향 PID — vendor 것을 대신 쓴다.

`vendor/admodule/pid.py` 는 MORAI 원본 그대로 두는 것이 리포 규칙이라 고치지
않는다. 대신 여기서 같은 인터페이스(`get_output`)로 감싸고, 원본에 없는 세
가지를 더한다. 셋 다 실제 주행에서 물린다.

1. **출력 제한.** 원본은 P·I·D 합을 그대로 돌려준다. `ControlInput` 이
   accel/brake 로 나눌 때 ±1 로 잘리므로 화면상으로는 멀쩡해 보이는데,
   잘린 만큼이 적분에 계속 쌓인다.

2. **적분 포화 방지(anti-windup).** 출력이 한계에 걸려 있는 동안 적분을 멈춘다.
   없으면 오르막·정체에서 적분이 부풀고, 목표에 도달한 뒤에도 한참 동안
   그만큼을 되갚느라 과속한다.

3. **미분 킥 제거.** 원본은 `previous_error = 0` 으로 시작해서 첫 프레임의
   미분항이 `error / dt` 로 튄다. 30 Hz 면 오차의 30 배다. 기동 직후 한 번
   스로틀이 최대로 꽂힌다. 여기서는 첫 호출의 미분을 건너뛰고, 그 뒤로는
   **측정값 미분**을 쓴다 — 목표 속도가 계단식으로 바뀌어도 튀지 않는다.
"""


class Pid:
    """vendor Pid 와 같은 자리에 끼운다. 생성 인자 이름도 같다."""

    def __init__(self, p_gain, i_gain, d_gain, sampling_time,
                 out_min=-1.0, out_max=1.0):
        self.p_gain = p_gain
        self.i_gain = i_gain
        self.d_gain = d_gain
        self.sampling_time = sampling_time
        self.out_min = out_min
        self.out_max = out_max

        self.integral_error = 0.0
        self._prev_measured = None      # 미분은 측정값으로 한다

    def reset(self):
        """정지·ABORT 뒤 다시 출발할 때 부른다. 묵은 적분을 버린다."""
        self.integral_error = 0.0
        self._prev_measured = None

    def get_output(self, target_value, current_value):
        dt = self.sampling_time
        error = target_value - current_value

        # 미분항 — 측정값 기준. 목표가 바뀌는 순간 튀지 않는다.
        if self._prev_measured is None:
            derivative = 0.0
        else:
            derivative = -(current_value - self._prev_measured) / dt
        self._prev_measured = current_value

        # 적분을 반영하기 전에 한 번 재 본다. 한계에 걸려 있고 오차가 같은
        # 방향이면 적분을 키우지 않는다 — 그게 anti-windup 이다.
        tentative = (self.p_gain * error
                     + self.i_gain * self.integral_error
                     + self.d_gain * derivative)
        saturated_high = tentative >= self.out_max and error > 0
        saturated_low = tentative <= self.out_min and error < 0
        if not (saturated_high or saturated_low):
            self.integral_error += error * dt

        out = (self.p_gain * error
               + self.i_gain * self.integral_error
               + self.d_gain * derivative)
        return max(self.out_min, min(self.out_max, out))
