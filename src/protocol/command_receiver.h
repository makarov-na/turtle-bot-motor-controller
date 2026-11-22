// --- Приём и разбор команд, watchdog: интерфейс ----------------------------
// CommandReceiver — чистый разборщик протокола: он не знает ни про привод, ни
// про Chassis. Наружу отдаёт разобранную команду, а решение, как её применить,
// принимает MotorController. Поток внедряется в конструкторе.
//
// Реализация — в command_receiver.cpp.

#ifndef COMMAND_RECEIVER_H
#define COMMAND_RECEIVER_H

#include <Arduino.h>

class CommandReceiver {
 public:
  // Вид команды определяется только литералом строки, а не значениями чисел:
  // set_speed → SetSpeed, stop → Stop (выбег), power_stop → PowerStop
  // (торможение). Как применить действие, решает MotorController.
  enum class Action : uint8_t { SetSpeed, Stop, PowerStop };

  struct Command {
    Action action;
    float linear;
    float angular;
  };

  explicit CommandReceiver(Stream &serial);

  // Читает порт до первой полной валидной команды. Возвращает true, если
  // команда разобрана и записана в out. Невалидные строки игнорируются.
  // Строка терминируется нулём перед разбором и очищается после, поэтому
  // результат разбора зависит только от байт самой строки.
  bool poll(uint32_t now, Command &out);

  // Возвращает true один раз, когда с последней валидной команды прошло
  // больше таймаута watchdog. Вызывающий сам решает, как остановить привод.
  bool watchdogExpired(uint32_t now);

  uint32_t counter() const;

  float lastLinear() const;

  float lastAngular() const;

 private:
  // Ёмкость буфера строки. Один байт резервируется под нуль-терминатор,
  // который ставится перед разбором, поэтому полезная длина строки —
  // kBufSize - 1 = 39 символов. Строки длиннее отбрасываются по cmdOverflow_.
  static const uint8_t kBufSize = 40;

  bool parseCommand_(char *buf, uint32_t now, Command &out);

  Stream *serial_ = nullptr;
  char cmdBuf_[kBufSize];
  uint8_t cmdLen_ = 0;
  bool cmdOverflow_ = false;
  uint32_t lastCommandMs_ = 0;
  bool watchdogTripped_ = true;
  uint32_t cmdCounter_ = 0;
  float lastLinear_ = 0.0f;
  float lastAngular_ = 0.0f;
};

#endif
