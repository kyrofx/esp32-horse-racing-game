#include <esp_system.h>

#include <race/Diagnostics.h>
#include <race/Hardware.h>

namespace {
using namespace race;
using wire::Kind;
using State = MotorTrial::State;

bool parseToken(const char* word, uint32_t& out) {
  if (strlen(word) != 8) return false;
  out = 0;
  while (*word) {
    const char c = *word++;
    uint8_t digit;
    if (c >= '0' && c <= '9') digit = c - '0';
    else if (c >= 'a' && c <= 'f') digit = c - 'a' + 10;
    else if (c >= 'A' && c <= 'F') digit = c - 'A' + 10;
    else return false;
    out = (out << 4) | digit;
  }
  return true;
}

const char* stateName(State state) {
  switch (state) {
    case State::Confirm: return "awaiting one-shot confirmation";
    case State::Driving: return "burst in progress";
    case State::Verify: return "power off; checking displacement";
    case State::Observe: return "power off; awaiting manual observation";
    case State::Fault: return "FAULT LATCHED";
    default: return "disarmed";
  }
}

class Controller {
 public:
  void begin() {
    const bool driverReady = driver_.begin();
    trial_.begin(millis(), driverReady);
    diag_.begin();
    diag_.oled.start();
    uart_.begin();
    sonar_.begin();
    if (const char* reason = trial_.lockReason()) diag_.console.log("Motor tests locked: %s.", reason);
    else diag_.console.log("Motor tests configured. Disarmed; a fresh confirmation is required for every burst.");
  }

  void tick() {
    serviceMotion(millis());
    uart_.poll([this](const wire::Frame& frame) { receive(frame, millis()); });
    peerChanged(millis());
    serviceMotion(millis());
    const uint32_t nowLeds = millis();
    if (!uart_.link.online(nowLeds) || elapsed(nowLeds, ledsReceivedAt_) >= config::kLinkTimeoutMs) remoteLedMask_ = 0;
    diag_.leds.setLedMask(remoteLedMask_, diag_.console);
    RangeSample sample;
    if (sonar_.poll(sample)) {
      const uint32_t now = millis();
      ranges_[1].sample(sample, now);
      trial_.sample(now, 1, sample);
      uint8_t data[7];
      wire::packSample(sample, data, shotSeq_);
      uart_.link.send(Kind::Sample, data, sizeof(data));
    }

    Console::Command cmd{};
    if (diag_.console.read(cmd)) command(cmd, millis());

    const uint32_t now = millis();
    serviceMotion(now);
    uart_.link.tick(now);
    reportChanges(now);
    if (diag_.stream && elapsed(now, reportAt_) >= config::kConsoleReportMs) {
      reportAt_ = now;
      ranges_[1].print(diag_.console, 2, now);
    }
    diag_.tick(now);
    drawPlayerPanel(now);
    diag_.console.flushSome();
  }

 private:
  void drawPlayerPanel(uint32_t now) {

    if (!showControls_ || (!gamePending_ && trial_.state() != State::Idle &&
                          trial_.state() != State::Fault)) return;

    char rows[4][22] = {"P2", "BUTTONS ----", "HOLD B4 FOR MENU"};
    const bool fresh = panelReceived_ && uart_.link.online(now) &&
                       elapsed(now, panelAt_) < config::kStatusFreshMs;
    if (!fresh) {
      strcpy(rows[3], uart_.link.online(now) ? "WAIT FOR P1 PANEL" : "NO LINK");
    } else {
      using Mode = wire::PanelMode;
      switch (panel_.mode) {
        case Mode::Menu: strcpy(rows[0], "P2 MENU"); break;
        case Mode::Play: strcpy(rows[0], "P2 PLAY"); break;
        case Mode::Debug: strcpy(rows[0], "P2 DEBUG"); break;
        case Mode::Setup: strcpy(rows[0], "P2 SET"); break;
        case Mode::Track: strcpy(rows[0], "P2 TEACH JUMPS"); break;
        case Mode::Jog: strcpy(rows[0], "P2 JOG"); break;
        case Mode::Misc: strcpy(rows[0], "P2 MISC"); break;
        case Mode::Motor: strcpy(rows[0], "P2 PWM BENCH"); break;
        case Mode::Test: strcpy(rows[0], "P2 TEST"); break;
      }
      for (uint8_t i = 0; i < 4; ++i)
        if (panel_.buttons & (1u << i)) rows[1][8 + i] = '1' + i;
      if (panel_.mode == Mode::Play && panel_.winner)
        snprintf(rows[3], 22, "P%u WINS", panel_.winner);
      else if (panel_.mode == Mode::Play && panel_.cue)
        snprintf(rows[3], 22, "PRESS %u   %u%%", panel_.cue, panel_.progress);
      else if (panel_.mode == Mode::Debug) {
        if (ranges_[1].last.state == RangeState::Valid &&
            elapsed(now, ranges_[1].receivedAt) < config::kSampleFreshMs)
          snprintf(rows[3], 22, "RANGE %u MM", ranges_[1].last.mm);
        else strcpy(rows[3], "NO RANGE");
      }
    }
    if (gamePending_) {
      snprintf(rows[2], 22, "P%u JUMP", jumpMotor_ + 1);
    } else if (trial_.state() == State::Fault) {
      strcpy(rows[2], "MOTOR FAULT");
    } else if (buttonActive()) {
      snprintf(rows[2], 22, "DRIVE %u%% PWM", activeDuty_);
    }
    diag_.oled.drawStatus(rows, diag_.console);
  }

  enum class ButtonDriveState { Disarmed, Ready, Driving, WaitForRelease };

  bool buttonArmed() const { return buttonDriveState_ != ButtonDriveState::Disarmed; }
  bool buttonActive() const { return buttonDriveState_ == ButtonDriveState::Driving; }

  bool buttonLinkFresh(uint32_t now) const {
    return uart_.link.online(now) && elapsed(now, buttonRxAt_) < config::kLinkTimeoutMs;
  }

  void setButtonDriveState(uint32_t now, ButtonDriveState next) {
    if (buttonActive() && next != ButtonDriveState::Driving) {
      buttonDrive_.off();
      buttonOffAt_ = now;
      activeDuty_ = 0;
      diag_.console.log("P1 motor drive off.");
    }
    buttonDriveState_ = next;
  }

  void stopMotion(uint32_t now, const char* reason) {
    setButtonDriveState(now, ButtonDriveState::Disarmed);
    endJump(now, wire::JumpResult::Interrupted);
    trial_.stop(now, reason);
  }

  void armButton(uint32_t now) {
    if (buttonArmed()) {
      diag_.console.log("P1 button already armed.");
      return;
    }
    if (board::kBench.enablePinsWired || !buttonLinkFresh(now) || lastButton_ != 1 ||
        diag_.busy() || gamePending_ || trial_.state() != State::Idle) {
      diag_.console.log("Requires jumper bench setup, live P1 link and released mapped button.");
      return;
    }
    showControls_ = true;
    setButtonDriveState(now, ButtonDriveState::Ready);
    diag_.console.log("P1 button armed for motor 1.");
  }

  bool startInputPwm(uint8_t motor, bool reverse, uint8_t duty, size_t periods) {
    constexpr size_t cycles = config::kButtonDriveMs * 1000UL / config::kButtonPeriodUs;
    rmt_item32_t pulses[cycles + 1]{};
    for (size_t i = 0; i < periods; ++i) {
      auto& pulse = pulses[i];
      pulse.level0 = 1;

      pulse.level1 = duty == 100;
      pulse.duration0 = config::kButtonPeriodUs * (duty == 100 ? 50 : duty) / 100;
      pulse.duration1 = config::kButtonPeriodUs - pulse.duration0;
    }
    return buttonDrive_.begin(board::kDirection[motor][reverse ? 1 : 0], board::kMotorRmt[motor], pulses, periods + 1) &&
           buttonDrive_.start();
  }

  void receiveButton(uint32_t now, uint8_t state) {
    buttonRxAt_ = now;
    const uint8_t previous = lastButton_;
    lastButton_ = state;
    if (!state) {
      setButtonDriveState(now, ButtonDriveState::Disarmed);
      return;
    }
    if (!localOledTest_) showControls_ = true;
    if (!buttonArmed()) return;
    if (state == 1) {
      setButtonDriveState(now, ButtonDriveState::Ready);
      return;
    }
    if (state == 6 || (previous >= 2 && state != previous)) {
      setButtonDriveState(now, ButtonDriveState::WaitForRelease);
      return;
    }
    if (buttonDriveState_ != ButtonDriveState::Ready) return;
    if (elapsed(now, buttonOffAt_) < config::kMinMotorOffMs) {
      setButtonDriveState(now, ButtonDriveState::WaitForRelease);
      return;
    }
    const uint8_t duty = config::kButtonDuty[state - 2];
    if (!startInputPwm(0, false, duty, config::kButtonDriveMs * 1000UL / config::kButtonPeriodUs)) {
      setButtonDriveState(now, ButtonDriveState::Disarmed);
      return;
    }
    buttonStarted_ = now;
    activeDuty_ = duty;
    setButtonDriveState(now, ButtonDriveState::Driving);
    diag_.console.log("P1 button %u: motor 1 forward at %u%%.", state - 1, duty);
  }

  bool sensorDrivePermitted(uint32_t now) const {
    return uart_.link.permitsMotion(now) && !diag_.busy() && bool(Serial);
  }

  void sendJumpResult(uint16_t seq, wire::JumpResult result) {
    uint8_t data[3];
    wire::put16(data, seq);
    data[2] = uint8_t(result);
    uart_.link.send(Kind::JumpResult, data, sizeof(data));
  }

  void endJump(uint32_t now, wire::JumpResult result) {
    if (!gamePending_) return;
    if (board::kBench.enablePinsWired) {
      const auto outputs = driver_.outputs();
      outputs.off(outputs.context);
      trial_.noteDriveOff(now);
    } else {
      buttonDrive_.off();
      buttonOffAt_ = now;
    }
    gamePending_ = false;
    sendJumpResult(gameSeq_, result);
  }

  void serviceMotion(uint32_t now) {
    if (buttonArmed() && !buttonLinkFresh(now))
      setButtonDriveState(now, ButtonDriveState::Disarmed);
    else if (buttonActive() && elapsed(now, buttonStarted_) >= config::kButtonDriveMs)
      setButtonDriveState(now, ButtonDriveState::WaitForRelease);

    trial_.tick(now, sensorDrivePermitted(now));
    if (!gamePending_) return;
    const uint16_t duration = board::kBench.enablePinsWired ? config::kMotorBurstMs : config::kJumpInputMs;
    if (!uart_.link.permitsMotion(now) || diag_.busy())
      endJump(now, wire::JumpResult::Interrupted);
    else if (elapsed(now, jumpStartedAt_) >= duration)
      endJump(now, wire::JumpResult::Complete);
  }

  void startJump(const wire::Frame& frame, uint32_t now) {
    const uint8_t motor = frame.data[0];
    const uint8_t reverse = frame.data[1];
    const bool useEnables = board::kBench.enablePinsWired;
    const bool cooled = useEnables ? trial_.cooldownComplete(now)
                                   : elapsed(now, buttonOffAt_) >= config::kMinMotorOffMs;
    if (motor >= 2 || reverse > 1 || gamePending_ || buttonArmed() || diag_.busy() ||
        trial_.state() != State::Idle || !cooled || !uart_.link.permitsMotion(now) ||
        (useEnables && trial_.lockReason())) {
      sendJumpResult(frame.seq, wire::JumpResult::Refused);
      return;
    }
    const auto outputs = driver_.outputs();
    const bool started = useEnables ? outputs.burst(outputs.context, motor, reverse)
                                    : startInputPwm(motor, reverse, config::kJumpInputDuty, config::kJumpPeriods);
    if (!started) {
      sendJumpResult(frame.seq, wire::JumpResult::Interrupted);
      return;
    }
    gameSeq_ = frame.seq;
    jumpMotor_ = motor;
    jumpStartedAt_ = millis();
    gamePending_ = true;
    showControls_ = true;
  }

  void peerChanged(uint32_t now) {
    const uint32_t session = uart_.link.peerSession();
    if (peer_ == session) return;
    if (peer_) stopMotion(now, "Node rebooted or changed UART session");
    gamePending_ = false;
    lastButton_ = 0;
    panelReceived_ = false;
    peer_ = session;
    ranges_[0] = {};
    trial_.invalidateSamples();
    remoteLedMask_ = 0;
  }

  void receive(const wire::Frame& frame, uint32_t now) {
    peerChanged(now);
    if (frame.kind == Kind::Stop || frame.kind == Kind::Test) {
      stopMotion(now, frame.kind == Kind::Stop ? "Node requested STOP" : "Node restarted diagnostics");
      if (frame.kind == Kind::Test) {
        localOledTest_ = false;
        showControls_ = false;
        diag_.start(now);
      } else diag_.console.log("STOP received from Node. Motor enables commanded off.");
      uart_.link.acknowledge(frame);
      return;
    }
    if (!uart_.link.online(now)) return;
    if (frame.kind == Kind::TimedJump) startJump(frame, now);
    else if (frame.kind == Kind::ButtonArm) armButton(now);
    else if (frame.kind == Kind::P1Button) receiveButton(now, frame.data[0]);
    else if (frame.kind == Kind::PlayerPanel) {
      if (!panel_.decode(frame.data)) return;
      panelAt_ = now;
      panelReceived_ = true;
      if (!localOledTest_ && panel_.mode != wire::PanelMode::Test) showControls_ = true;
    } else if (frame.kind == Kind::LedState) {
      remoteLedMask_ = frame.data[0];
      ledsReceivedAt_ = now;
    } else if (frame.kind == Kind::SampleRequest && sonar_.start(now)) {
      shotSeq_ = frame.seq;
    } else if (frame.kind == Kind::Sample) {
      RangeSample sample;
      if (wire::get16(frame.data + 5) == 0 && wire::unpackSample(frame, sample)) {
        ranges_[0].sample(sample, now);
        trial_.sample(now, 0, sample);
      }
    }
  }

  void reportChanges(uint32_t now) {
    const bool online = uart_.link.online(now);
    if (online != wasOnline_) {
      wasOnline_ = online;
      diag_.linkStatus(uart_.link, now);
    }
    const auto state = trial_.state();
    if (state != lastState_) {
      if (state == State::Verify) diag_.console.log("Burst ended; both enables commanded off. Checking settled sonar readings.");
      if (state == State::Observe) diag_.console.log("Detected %d mm displacement. Check correct motor and direction, then motor result ok/fail.", int(trial_.movementMm()));
      if (state == State::Fault) diag_.console.log("Motor %u %s FAIL: %s. Off; fault latched.", trial_.motor() + 1,
                                                  trial_.reverse() ? "reverse" : "forward", trial_.fault());
      if (state == State::Idle && lastState_ == State::Confirm) diag_.console.log("No burst; the pending confirmation was cleared.");
      lastState_ = state;
    }
    if (online) {
      const uint8_t body[wire::kStatusSize] = {
          uint8_t(diag_.oled.bus()), uint8_t(diag_.oled.display()), uint8_t(diag_.leds.verdict()),
          uint8_t(trial_.verdict(0)), uint8_t(trial_.verdict(1)),
          uint8_t(buttonArmed() ? 3 : state == State::Fault ? 2 : !board::kBench.enablePinsWired ? 4 : trial_.lockReason() ? 0 : 1), diag_.leds.appliedMask(), uint8_t(buttonActive() ? activeDuty_ : 0)};
      if ((memcmp(body, lastReport_, sizeof(body)) != 0 || elapsed(now, sendAt_) >= config::kStatusPeriodMs) &&
          uart_.link.send(Kind::Status, body, sizeof(body))) {
        memcpy(lastReport_, body, sizeof(body));
        sendAt_ = now;
      }
    }
  }

  void motorStatus(uint32_t now) {
    diag_.console.log("P1 button bench: %s", buttonArmed() ? "armed" : "disarmed");
    if (const char* reason = trial_.lockReason()) diag_.console.log("Motor tests LOCKED: %s.", reason);
    else {
      diag_.console.log("Motors %s | Node permit: %s | burst %u ms at %u%% enable duty", stateName(trial_.state()),
                        uart_.link.permitsMotion(now) ? "yes" : "no", config::kMotorBurstMs, config::kMotorDutyPercent);
      diag_.console.log("Recorded motor supply %u mV; external limit setting %u mA (no current sensor).",
                        board::kBench.measuredSupplyMv, board::kBench.supplyLimitSettingMa);
    }
    for (uint8_t i = 0; i < 2; ++i) {
      diag_.console.log("Motor %u: %s | forward: %s | reverse: %s", i + 1, label(trial_.verdict(i)),
                        label(trial_.direction(i, false)), label(trial_.direction(i, true)));
    }
    if (trial_.fault()) diag_.console.log("Latched: %s. Remove motor power and inspect before motor clear inspected.", trial_.fault());
  }

  void motorCommand(const Console::Command& cmd, uint32_t now) {
    if (gamePending_ && !is(cmd, 1, "status")) {
      diag_.console.log("Stop the standalone burst before starting a console trial.");
      return;
    }
    if (cmd.count == 2 && is(cmd, 1, "status")) {
      motorStatus(now);
    } else if (cmd.count == 4 && is(cmd, 1, "prepare") && (is(cmd, 2, "1") || is(cmd, 2, "2")) &&
               (is(cmd, 3, "fwd") || is(cmd, 3, "rev"))) {
      const uint8_t motor = cmd.words[2][0] - '1';
      const bool reverse = is(cmd, 3, "rev");
      const uint32_t random = esp_random();
      const uint32_t token = random ? random : 1;
      if (const char* reason = trial_.prepare(now, motor, reverse, token, sensorDrivePermitted(now))) {
        diag_.console.log("Refused: %s.", reason);
      } else {
        const MotorSpec& spec = board::kBench.motors[motor];
        diag_.console.log("Motor %u %s: %s, rated %u mV; one %u ms burst at %u%% duty.", motor + 1,
                          reverse ? "reverse" : "forward", spec.model, spec.ratedMv, config::kMotorBurstMs, config::kMotorDutyPercent);
        diag_.console.log("Check wiring, supply/current limit, clearance and disconnect. To authorize: motor confirm %08lX (%u s).",
                          (unsigned long)token, config::kConfirmMs / 1000);
      }
    } else if (cmd.count == 3 && is(cmd, 1, "confirm")) {
      uint32_t token = 0;
      parseToken(cmd.words[2], token);
      if (const char* reason = trial_.confirm(now, token, sensorDrivePermitted(now))) diag_.console.log("Refused: %s.", reason);
      else diag_.console.log("Motor %u %s burst commanded. Press ! to abort.", trial_.motor() + 1, trial_.reverse() ? "reverse" : "forward");
    } else if (cmd.count == 3 && is(cmd, 1, "result") && confirmation(cmd, 2)) {
      const bool ok = is(cmd, 2, "ok");
      if (!trial_.recordObservation(now, ok)) diag_.console.log("No completed displacement test awaiting an observation.");
      else diag_.console.log("Motor %u %s %s (operator).", trial_.motor() + 1, trial_.reverse() ? "reverse" : "forward", ok ? "PASS" : "FAIL");
    } else if (cmd.count == 3 && is(cmd, 1, "clear") && is(cmd, 2, "inspected")) {
      if (!trial_.clearFault()) diag_.console.log("No latched fault to clear.");
      else {
        trial_.invalidateSamples();
        diag_.console.log("Fault cleared; disarmed. Results retained. A new prepare and confirmation are required.");
      }
    } else {
      diag_.console.log("Motor commands: motor status | motor prepare <1|2> <fwd|rev> | motor confirm <token>");
      diag_.console.log("motor result ok/fail | motor clear inspected | ! or stop");
    }
  }

  void command(const Console::Command& cmd, uint32_t now) {
    if (cmd.count == 2 && is(cmd, 0, "button") && is(cmd, 1, "arm")) {
      armButton(now);
    } else if (cmd.count == 1 && is(cmd, 0, "test")) {
      stopMotion(now, "operator restarted diagnostics");
      localOledTest_ = true;
      showControls_ = false;
      diag_.start(now);
      diag_.console.log("P2 test started. Node schedules both sonar sensors and monitors all buttons.");
    } else if (cmd.count == 1 && (is(cmd, 0, "stop") || is(cmd, 0, "!"))) {
      stopMotion(now, "operator stopped trial");
      diag_.console.log("STOP: both enables commanded off; any pending confirmation cleared.");
    } else if (cmd.count == 1 && is(cmd, 0, "status")) {
      diag_.status();
      diag_.linkStatus(uart_.link, now);
      ranges_[0].print(diag_.console, 1, now);
      ranges_[1].print(diag_.console, 2, now);
      motorStatus(now);
    } else if (is(cmd, 0, "motor")) motorCommand(cmd, now);
    else if (!diag_.command(cmd)) {
      diag_.console.log("Commands: help | test | status | stream on/off | oled ok/fail | led <1-4> ok/fail");
      diag_.console.log("Enter motor for bench commands or ! to stop. Test mode only.");
    }
  }

  bool showControls_ = true, localOledTest_ = false;
  bool panelReceived_ = false;
  uint32_t panelAt_ = 0;
  wire::PlayerPanel panel_;
  bool gamePending_ = false;
  uint16_t gameSeq_ = 0;
  uint8_t jumpMotor_ = 0;
  uint32_t jumpStartedAt_ = 0;
  PulseOutput buttonDrive_;
  ButtonDriveState buttonDriveState_ = ButtonDriveState::Disarmed;
  uint32_t buttonStarted_ = 0, buttonOffAt_ = 0, buttonRxAt_ = 0;
  uint8_t lastButton_ = 0, activeDuty_ = 0;
  MotorDriver driver_;
  MotorTrial trial_{board::kBench, driver_.outputs()};
  Uart uart_{wire::Role::Nano};
  Sonar sonar_;
  Diagnostics diag_;
  RangeLog ranges_[2];
  uint32_t peer_ = 0, sendAt_ = 0, reportAt_ = 0;
  uint32_t ledsReceivedAt_ = 0;
  uint16_t shotSeq_ = 0;
  uint8_t remoteLedMask_ = 0;
  uint8_t lastReport_[wire::kStatusSize] = {0xff};
  State lastState_ = State::Idle;
  bool wasOnline_ = false;
};

Controller controller;
}

void setup() { controller.begin(); }
void loop() { controller.tick(); }
