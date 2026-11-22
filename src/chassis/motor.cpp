// --- Мотор, PID: реализация -------------------------------------------------

#include "motor.h"

#include <math.h>

#include "../app_config.h"

namespace {

const float kPidKp = 1.5f;
// Ki отвечает не за разгон, а за добор статической недодачи прямой связи.
// До уставки контур выходит за ~0.2 с (это делает FF), а потом интегратор
// подтягивает остаток: на 30 мм/с прямой связи не хватает ~35 ШИМ, на 180 —
// ~8. Скорость набора проверена на живых замерах: di/dt ≈ ошибке в мм/с,
// поэтому время добора t ≈ ΔШИМ/(Ki·e). При 1.5 на низах это 3-5 с.
//
// Поднято до 2.5 по напольному замеру (одинаковые условия, разница только
// в Ki): добор до 1 мм/с на 30 мм/с сократился с 4.5 до 2.6 с, на 90 — с
// 4.4 до 2.7 с, площадь ошибки меньше на 14%. В мёртвой зоне на 15 мм/с
// простои колёс упали вдвое (15/25 -> 7/25), автоколебаний нет.
//
// Цена: на 30 мм/с перерегулирование выросло с 2% до 12% (это 0.3 мм/с
// относительно уставки) — быстрый интегратор перелетает, пока ошибка долго
// держится в мёртвой зоне. На 60-180 оно не изменилось: там его задаёт
// асимметрия прямой связи, а не Ki.
//
// Предел по устойчивости далеко (для пласта с EMA и периодом до 200 мс —
// Ki≈11), поэтому потолок задаёт перерегулирование: при 3.0 это ~7% по
// модели, при 4.0 уже ~12%. Выше 3.0 не поднимать без нового живого
// замера: выигрыш по времени падает до 10-15%, а раскачка на низах и в
// мёртвой зоне растёт.
//
// На верхах (240 мм/с и выше) рост Ki почти ничего не даёт, а на 300 —
// ровно ноль: выход упирается в 255 и anti-windup держит интегратор.
// Там время выхода задаётся прямой связью, а не этим коэффициентом.
const float kPidKi = 2.5f;
const float kPidKd = 0.0f;
const float kPidIntegralLimit = 500.0f;

// Прямая связь: компенсирует усилие, нужное мосту для поддержания скорости.
// Полная шкала ШИМ 255 ~= V_MAX мм/с, поэтому коэффициент 255/V_MAX≈0.85.
// Без неё на низких целях (напр. 30 мм/с) контур может выдать максимум
// Kp·30 + Ki·I_limit ≈ 45+40 = 85 ШИМ, а редуктор 90:1 трогается только
// c ~60 ШИМ — бот "жужжит" и не едет. FF добавляет ~0.85·setpoint сразу.
const float kPidFf = 255.0f / kVMaxMmS;

}  // namespace

Motor::Motor(uint8_t pwm, uint8_t in1, uint8_t in2, int8_t sign, Encoder &enc)
    : pinPwm_(pwm), pinIn1_(in1), pinIn2_(in2), sign_(sign), encoder_(enc) {}

MotorTelemetry Motor::telemetry() const {
  return MotorTelemetry{measuredLinear_, lastOut_, integral_};
}

void Motor::init() {
  pinMode(pinPwm_, OUTPUT);
  pinMode(pinIn1_, OUTPUT);
  pinMode(pinIn2_, OUTPUT);
  coast();
}

void Motor::setTarget(float target) {
  // Переход уставки из ненулевой в ровно нулевую: однократный сброс
  // интегратора, чтобы накопленный windup не удерживал колесо в движении.
  // Повторные нулевые heartbeat-команды сюда не попадают: targetLinear_ уже 0.
  if (targetLinear_ != 0.0f && target == 0.0f) {
    resetIntegral();
  }
  targetLinear_ = target;
}

// Одна итерация контура: замер, PID и выдача ШИМ. Порядок шагов прежний —
// сначала измерение, затем закон управления, затем мост.
void Motor::tick(float dtSec) {
  // Измерение приходит в системе энкодера; знак колеса переводит его в
  // систему робота. Контур и телеметрия работают только в системе робота.
  measuredLinear_ = encoder_.measureSpeed(dtSec) * (float)sign_;
  lastOut_ = pidUpdate(targetLinear_, measuredLinear_, dtSec);
  applyPwm(lastOut_);
}

void Motor::rebaseEncoder() {
  encoder_.rebase();
}

void Motor::resetPid() {
  integral_ = 0.0f;
  prevError_ = 0.0f;
  encoder_.resetFilter();
}

// Сброс только состояния ПИД: измерение, его фильтр и последний выход не
// трогаются, поэтому контур продолжает работать без выброса.
void Motor::resetIntegral() {
  integral_ = 0.0f;
  prevError_ = 0.0f;
}

void Motor::brake() {
  digitalWrite(pinIn1_, HIGH);
  digitalWrite(pinIn2_, HIGH);
  analogWrite(pinPwm_, 255);
}

void Motor::coast() {
  digitalWrite(pinIn1_, LOW);
  digitalWrite(pinIn2_, LOW);
  analogWrite(pinPwm_, 0);
}

float Motor::pidUpdate(float setpoint, float feedback, float dt) {
  float error = setpoint - feedback;
  float derivative = dt > 0.0f ? (error - prevError_) / dt : 0.0f;
  prevError_ = error;

  // Условное интегрирование (anti-windup): пока выход упирается в предел моста
  // в сторону ошибки, интегратор не копим. На старте с нуля ошибка ~120 мм/с,
  // и при Ki=1.5 за время разгона накопились бы десятки ШИМ, которые потом
  // рассасываются секундами — это общий перелёт по скорости, а не выравнивание.
  float drive = kPidFf * setpoint + kPidKp * error + kPidKd * derivative;
  float candidate = drive + kPidKi * integral_;
  bool saturated = (candidate > 255.0f && error > 0.0f) ||
                   (candidate < -255.0f && error < 0.0f);
  if (!saturated) {
    integral_ += error * dt;
    integral_ = constrain(integral_, -kPidIntegralLimit, kPidIntegralLimit);
  }

  float out = drive + kPidKi * integral_;
  return constrain(out, -255.0f, 255.0f);
}

void Motor::applyPwm(float pwmCmd) {
  // Выход контура — в системе робота; мост получает систему мотора.
  float motorCmd = (float)sign_ * pwmCmd;
  bool motorForward = motorCmd >= 0.0f;
  if (motorForward) {
    digitalWrite(pinIn1_, LOW);
    digitalWrite(pinIn2_, HIGH);
  } else {
    digitalWrite(pinIn1_, HIGH);
    digitalWrite(pinIn2_, LOW);
  }
  analogWrite(pinPwm_, (int)constrain(fabsf(motorCmd), 0.0f, 255.0f));
}
