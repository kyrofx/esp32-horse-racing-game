#include <Preferences.h>
#include <esp_system.h>

#include <race/ButtonPairing.h>
#include <race/ButtonTracker.h>
#include <race/Diagnostics.h>
#include <race/Hardware.h>

namespace {
using namespace race;
using wire::Kind;
constexpr char kMappingNamespace[] = "race-pairing";
constexpr char kMappingKey[] = "map-v2";
constexpr char kLedMappingKey[] = "led-map-v1";
constexpr char kTrackKey[] = "track-v1";

struct Track {
  uint16_t start = 0;
  uint16_t finish = 0;
  bool valid() const {
    return start >= config::kSonarMinMm && start <= config::kSonarMaxMm &&
           finish >= config::kSonarMinMm && finish <= config::kSonarMaxMm &&
           abs(int(finish) - int(start)) >= 2 * config::kRaceStartToleranceMm;
  }
};

class Controller {
 public:
  void begin() {
    diag_.begin();
    diag_.oled.start();
    uart_.begin();
    sonar_.begin();
    for (uint8_t i = 0; i < 8; ++i) {
      pinMode(board::kButtons[i], board::buttonMode(board::kButtons[i]));
    }
    resetButtons(millis());
    loadMapping(kMappingKey, mapping_);
    for (uint8_t i = 0; i < 8; ++i) ledMapping_.inputForLed[i] = i % 4;
    loadMapping(kLedMappingKey, ledMapping_);
    Preferences storage;
    if (storage.begin(kMappingNamespace, true) && storage.getBytesLength(kTrackKey) == sizeof(tracks_))
      storage.getBytes(kTrackKey, tracks_, sizeof(tracks_));
    reportPairing();
  }

  void tick() {
    uart_.poll([this](const wire::Frame& frame) { receive(frame, millis()); });
    peerChanged(millis());
    Console::Command cmd{};
    if (diag_.console.read(cmd)) command(cmd, millis());

    const uint32_t now = millis();
    uart_.link.tick(now, permit_);
    reportLink(now);
    serviceGame(now);
    updateButtonLeds(now);
    RangeSample sample;
    if (sonar_.poll(sample)) {
      sampleRange(0, sample, now);
      uint8_t data[7];
      wire::packSample(sample, data);
      uart_.link.send(Kind::Sample, data, sizeof(data));
    }
    scheduleSonar(now);
    serviceGame(now);
    if (diag_.stream && elapsed(now, reportAt_) >= config::kConsoleReportMs) {
      reportAt_ = now;
      ranges_[0].print(diag_.console, 1, now);
      ranges_[1].print(diag_.console, 2, now);
    }
    diag_.tick(now);
    drawScreen(now);
    sendPlayerPanel(now);
    diag_.console.flushSome();
  }

 private:
  using Screen = wire::PanelMode;

  void drawScreen(uint32_t now) {
    if (diag_.oled.busy()) return;
    char rows[4][22]{};
    if (pairing_.active()) {
      const uint8_t step = pairing_.step();
      strcpy(rows[0], pairingLeds_ ? "LED SETUP" : "BUTTON SETUP");
      snprintf(rows[1], 22, "P%u %s %u", step / 4 + 1, pairingLeds_ ? "LED" : "BUTTON", step % 4 + 1);
      strcpy(rows[2], "PRESS ONE BUTTON");
      strcpy(rows[3], "THEN RELEASE");
      diag_.oled.drawStatus(rows, diag_.console);
      return;
    }
    switch (screen_) {
      case Screen::Motor: {
        const bool fresh = uart_.link.online(now) && freshNanoStatus(now);
        const uint8_t duty = fresh ? remote_[7] : 0;
        strcpy(rows[0], "P1 MOTOR 1");
        if (duty) snprintf(rows[1], sizeof(rows[1]), "RUNNING %u%% PWM", duty);
        else snprintf(rows[1], sizeof(rows[1]), "%s", !fresh ? "NO LINK" : remote_[5] == 3 ? "READY" : "DISARMED");
        for (uint8_t row = 0; row < 2; ++row) {
          char* line = rows[row + 2];
          for (uint8_t col = 0; col < 2; ++col) {
            const uint8_t i = 2 * row + col;
            const uint8_t input = mapping_.inputForLed[i];
            if (input >= 4) snprintf(line + col * 11, 22 - col * 11, "%u UNPAIRED", i + 1);
            else snprintf(line + col * 11, 22 - col * 11, "%u G%02u %u%%", i + 1,
                     board::kButtons[input], config::kButtonDuty[i]);
            if (!col) memset(line + strlen(line), ' ', 11 - strlen(line));
          }
        }
        break;
      }
      case Screen::Menu:
        strcpy(rows[0], "P2 BUTTONS SELECT");
        strcpy(rows[1], "1 PLAY   2 DEBUG");
        strcpy(rows[2], "3 SET    4 MISC");
        strcpy(rows[3], "HOLD P2 B4 HOME");
        break;
      case Screen::Debug:
        snprintf(rows[0], 22, "UART %s  NANO %s", uart_.link.online(now) ? "OK" : "FAIL",
                 freshNanoStatus(now) ? "OK" : "WAIT");
        for (uint8_t lane = 0; lane < 2; ++lane) {
          char keys[] = "----";
          for (uint8_t i = 0; i < 4; ++i)
            if (liveButtons_[lane] & (1u << i)) keys[i] = '1' + i;
          char range[10];
          if (freshRange(lane, now)) snprintf(range, sizeof(range), "%u MM", ranges_[lane].last.mm);
          else if (lane == 0 && ranges_[lane].last.state == RangeState::Timeout)
            snprintf(range, sizeof(range), "%s", sonar_.timeoutDetail());
          else snprintf(range, sizeof(range), "%s", rangeLabel(ranges_[lane].last.state));
          snprintf(rows[lane + 1], 22, "P%u %s %s", lane + 1, keys, range);
        }
        snprintf(rows[3], 22, "%s", freshNanoStatus(now) && remote_[5] == 2 ? "MOTOR FAULT" : "HOLD P2 B4 HOME");
        break;
      case Screen::Setup:
        strcpy(rows[0], "SET");
        strcpy(rows[1], "1 BUTTONS   2 LEDS");
        strcpy(rows[2], "3 TRACK     4 JOG");
        snprintf(rows[3], 22, "%s", gameNote_ ? gameNote_ : "P2 BUTTONS SELECT");
        break;
      case Screen::Misc:
        strcpy(rows[0], "MISC");
        strcpy(rows[1], "1 OLED LED TEST");
        strcpy(rows[2], "2 PWM BENCH");
        strcpy(rows[3], "HOLD P2 B4 HOME");
        break;
      case Screen::Track:
        snprintf(rows[0], 22, "P1 %u TO %u MM", tracks_[0].start, tracks_[0].finish);
        snprintf(rows[1], 22, "P2 %u TO %u MM", tracks_[1].start, tracks_[1].finish);
        strcpy(rows[2], "1 2 P1   3 4 P2");
        snprintf(rows[3], 22, "%s", gameNote_ ? gameNote_ : "START THEN FINISH");
        break;
      case Screen::Jog:
        snprintf(rows[0], 22, "JOG P%u   P2 SELECT", jogLane_ + 1);
        strcpy(rows[1], "P1 B1 FWD  B2 REV");
        if (freshRange(jogLane_, now)) snprintf(rows[2], 22, "%u MM", ranges_[jogLane_].last.mm);
        else strcpy(rows[2], "NO RANGE");
        snprintf(rows[3], 22, "%s", gameNote_ ? gameNote_ : gamePending_ ? "CHECKING MOVEMENT" : "HOLD P2 B4 HOME");
        break;
      case Screen::Play:
        strcpy(rows[0], gameWinner_ ? (gameWinner_ == 1 ? "P1 WINS" : "P2 WINS") : "HORSE RACE");
        for (uint8_t i = 0; i < 2; ++i) {
          if (raceActive_) snprintf(rows[i + 1], 22, "P%u BUTTON %u %u%%", i + 1, prompts_[i] + 1, progress(i));
          else if (tracks_[i].valid() && freshRange(i, now)) snprintf(rows[i + 1], 22, "P%u %u MM", i + 1, ranges_[i].last.mm);
          else snprintf(rows[i + 1], 22, "P%u %s", i + 1, tracks_[i].valid() ? "NO RANGE" : "SET TRACK");
        }
        snprintf(rows[3], 22, "%s", gameNote_ ? gameNote_ : gamePending_ ? "CHECKING MOVEMENT" :
                 raceActive_ ? (coolingDown(now) ? "WAIT FOR MOTOR" : "PRESS LIT BUTTON") : "P2 B1 START");
        break;
      case Screen::Test: return;
    }
    diag_.oled.drawStatus(rows, diag_.console);
  }

  void requestButtonArm(uint32_t now) {
    if (uart_.link.online(now) && uart_.link.send(Kind::ButtonArm, nullptr, 0))
      diag_.console.log("Requested P1 button arm. Check Nano state with status.");
  }

  void updateMenu(uint32_t now, uint8_t mask, bool motorButtonsReleased) {
    if (pairing_.active()) {
      menuButton_ = 0;
      return;
    }
    const uint8_t prior = menuButton_;
    menuButton_ = mask;
    if (mask != prior) {
      menuPressedAt_ = now;

      if (prior == 0) menuHoldUsed_ = false;
      if (prior && mask) menuHoldUsed_ = true;
    }
    if (mask == 8 && !menuHoldUsed_ && elapsed(now, menuPressedAt_) >= config::kMenuHoldMs) {
      menuHoldUsed_ = true;
      stopMotion(now, nullptr);
      screen_ = Screen::Menu;
    }
    if (mask || !prior || menuHoldUsed_) return;
    if (screen_ == Screen::Menu) {
      gameNote_ = nullptr;
      switch (prior) {
        case 1: screen_ = Screen::Play; gameWinner_ = 0; break;
        case 2: screen_ = Screen::Debug; break;
        case 4: screen_ = Screen::Setup; break;
        case 8: screen_ = Screen::Misc; break;
      }
    } else if (screen_ == Screen::Setup) {
      gameNote_ = nullptr;
      switch (prior) {
        case 1: startPairing(now, false); break;
        case 2: startPairing(now, true); break;
        case 4: screen_ = Screen::Track; break;
        case 8: screen_ = Screen::Jog; break;
      }
    } else if (screen_ == Screen::Track && (prior == 1 || prior == 2 || prior == 4 || prior == 8)) {
      captureTrack(now, prior);
    } else if (screen_ == Screen::Jog && (prior == 1 || prior == 2) && !gamePending_) {
      jogLane_ = prior == 1 ? 0 : 1;
      gameNote_ = nullptr;
    } else if (screen_ == Screen::Misc) {
      if (prior == 1) startTests(now);
      if (prior == 2) screen_ = Screen::Motor;
    } else if (screen_ == Screen::Play && prior == 1 && !raceActive_ && motorButtonsReleased) {
      startRace(now);
    } else if (screen_ == Screen::Motor && prior == 1 && motorButtonsReleased && !diag_.busy()) {
      pendingButtonArm_ = true;
    }
  }

  static const char* rangeLabel(RangeState state) {
    switch (state) {
      case RangeState::Timeout: return "TIMEOUT";
      case RangeState::OutOfRange: return "OUT RANGE";
      case RangeState::HardwareError: return "ERROR";
      default: return "WAIT";
    }
  }

  void sampleRange(uint8_t lane, const RangeSample& sample, uint32_t now) {
    const auto& old = ranges_[lane];
    stableRange_[lane] = sample.state == RangeState::Valid && freshRange(lane, now) &&
                         abs(int(sample.mm) - int(old.last.mm)) <= config::kStationaryJitterMm;
    ranges_[lane].sample(sample, now);
  }

  bool freshRange(uint8_t lane, uint32_t now) const {
    return ranges_[lane].last.state == RangeState::Valid &&
           elapsed(now, ranges_[lane].receivedAt) < config::kSampleFreshMs;
  }

  void captureTrack(uint32_t now, uint8_t selection) {
    const uint8_t lane = selection >= 4 ? 1 : 0;
    const bool finish = selection == 2 || selection == 8;
    if (!freshRange(lane, now) || !stableRange_[lane]) {
      gameNote_ = "NEED STABLE RANGE";
      return;
    }
    Track candidate = tracks_[lane];
    (finish ? candidate.finish : candidate.start) = ranges_[lane].last.mm;
    if (candidate.start && candidate.finish && !candidate.valid()) {

      (finish ? candidate.start : candidate.finish) = 0;
    }
    Track saved[2] = {tracks_[0], tracks_[1]};
    saved[lane] = candidate;
    Preferences storage;
    if (!storage.begin(kMappingNamespace, false) ||
        storage.putBytes(kTrackKey, saved, sizeof(saved)) != sizeof(saved)) {
      gameNote_ = "SAVE FAILED";
      return;
    }
    tracks_[lane] = candidate;
    gameNote_ = candidate.valid() ? "TRACK SAVED" : finish ? "SET START" : "SET FINISH";
  }

  bool gameHardwareReady(uint32_t now) const {
    return freshNanoStatus(now) && remote_[5] == 1;
  }

  unsigned progress(uint8_t lane) const {
    const auto& track = tracks_[lane];
    const int percent = 100 * (int(ranges_[lane].last.mm) - int(track.start)) /
                        (int(track.finish) - int(track.start));
    return unsigned(constrain(percent, 0, 100));
  }

  void choosePrompt(uint8_t lane) {
    prompts_[lane] = (prompts_[lane] + 1 + esp_random() % 3) % 4;
  }

  void startRace(uint32_t now) {
    gameWinner_ = 0;
    if (!mapping_.valid()) { gameNote_ = "SET BUTTONS FIRST"; return; }
    if (!tracks_[0].valid() || !tracks_[1].valid()) { gameNote_ = "SET BOTH TRACKS"; return; }
    if (!freshRange(0, now) || !freshRange(1, now)) { gameNote_ = "CHECK BOTH SENSORS"; return; }
    if (!gameHardwareReady(now)) { gameNote_ = "MOTORS LOCKED"; return; }
    for (uint8_t i = 0; i < 2; ++i) {
      if (!stableRange_[i] || abs(int(ranges_[i].last.mm) - int(tracks_[i].start)) > config::kRaceStartToleranceMm) {
        gameNote_ = "MOVE BOTH TO START";
        return;
      }
      choosePrompt(i);
    }
    gameNote_ = nullptr;
    raceActive_ = permit_ = true;
  }

  void clearMotionPermission(uint32_t now, const char* note) {
    if (gamePending_) gameFinishedAt_ = now;
    raceActive_ = false;
    gamePending_ = false;
    permit_ = false;
    pendingButtonArm_ = false;
    gameNote_ = note;
  }

  void stopMotion(uint32_t now, const char* note) {
    clearMotionPermission(now, note);
    uart_.link.request(Kind::Stop, now);
  }

  void serviceGame(uint32_t now) {
    if ((raceActive_ || gamePending_) && !uart_.link.online(now)) stopMotion(now, "LINK LOST");
    else if (raceActive_ && (!freshRange(0, now) || !freshRange(1, now))) stopMotion(now, "SENSOR LOST");
    else if (gamePending_ && elapsed(now, gameSentAt_) >= config::kRaceReplyMs) stopMotion(now, "MOTOR NO REPLY");
  }

  bool coolingDown(uint32_t now) const {
    return gameSent_ && elapsed(now, gameFinishedAt_) < config::kMinMotorOffMs;
  }

  void requestGameBurst(uint32_t now, uint8_t lane, bool reverse) {
    if (gamePending_) return;
    if (!gameHardwareReady(now) || !freshRange(lane, now)) {
      stopMotion(now, !freshRange(lane, now) ? "CHECK SENSOR" : "MOTORS LOCKED");
      return;
    }
    if (coolingDown(now) || !stableRange_[lane]) return;
    if (raceActive_ && progress(lane) == 100) {
      stopMotion(now, "HORSE PAST FINISH");
      return;
    }
    if (!permit_) {
      permit_ = true;
      gameNote_ = "PRESS AGAIN TO JOG";
      return;
    }
    const uint8_t direction = raceActive_ ? (tracks_[lane].finish > tracks_[lane].start ? 2 : 0) : 1;
    const uint8_t body[] = {lane, uint8_t(reverse), direction};
    if (!uart_.link.send(Kind::GameBurst, body, sizeof(body), &gameSeq_)) return;
    gameNote_ = nullptr;
    gamePending_ = gameSent_ = true;
    gameLane_ = lane;
    gameSentAt_ = now;
  }

  void handleGameResult(const wire::Frame& frame, uint32_t now) {
    if (!gamePending_ || wire::get16(frame.data) != gameSeq_) return;
    gamePending_ = false;
    gameFinishedAt_ = now;
    if (frame.data[2] != uint8_t(wire::GameResult::Moved)) {
      stopMotion(now, frame.data[2] == uint8_t(wire::GameResult::Fault) ? "MOTOR FAULT" : "BURST REFUSED");
      return;
    }
    if (!raceActive_) { gameNote_ = "MOVED"; return; }
    if (!freshRange(gameLane_, now)) { stopMotion(now, "SENSOR LOST"); return; }
    if (progress(gameLane_) == 100) {
      gameWinner_ = gameLane_ + 1;
      stopMotion(now, "P2 B1 NEW RACE");
    } else {
      choosePrompt(gameLane_);
    }
  }

  void controlGame(uint32_t now, const uint8_t (&buttons)[2]) {
    const bool pressed1 = previousGameButtons_[0] == 0 && buttons[0];
    const bool pressed2 = previousGameButtons_[1] == 0 && buttons[1] && buttons[1] != 8;
    const bool tappedP2B4 = previousGameButtons_[1] == 8 && !buttons[1] && !menuHoldUsed_;
    previousGameButtons_[0] = buttons[0];
    previousGameButtons_[1] = buttons[1];
    if (screen_ == Screen::Jog && pressed1 && (buttons[0] == 1 || buttons[0] == 2)) {
      requestGameBurst(now, jogLane_, buttons[0] == 2);
    } else if (raceActive_) {
      const bool correct[] = {pressed1 && buttons[0] == (1u << prompts_[0]),
                              prompts_[1] == 3 ? tappedP2B4 : pressed2 && buttons[1] == (1u << prompts_[1])};
      const uint8_t nextLane = gameLane_ ^ 1;
      if (correct[nextLane]) requestGameBurst(now, nextLane, false);
      else if (correct[gameLane_]) requestGameBurst(now, gameLane_, false);
    }
  }

  static bool pressed(uint8_t i) { return digitalRead(board::kButtons[i]) == board::kButtonPressed; }

  void resetButtons(uint32_t now) {
    for (uint8_t i = 0; i < 8; ++i) buttons_[i].reset(pressed(i), now);
  }

  void loadMapping(const char* key, ButtonMapping& mapping) {
    Preferences storage;
    if (!storage.begin(kMappingNamespace, true)) return;
    ButtonMapping loaded;
    if (storage.getBytesLength(key) == sizeof(loaded.inputForLed) &&
        storage.getBytes(key, loaded.inputForLed, sizeof(loaded.inputForLed)) == sizeof(loaded.inputForLed) &&
        loaded.valid()) {
      mapping = loaded;
    }
  }

  bool saveMapping(const char* key, const ButtonMapping& mapping) {
    Preferences storage;
    return storage.begin(kMappingNamespace, false) &&
           storage.putBytes(key, mapping.inputForLed, sizeof(mapping.inputForLed)) == sizeof(mapping.inputForLed);
  }

  void reportPairing() {
    if (pairing_.active()) {
      const uint8_t step = pairing_.step();
      diag_.console.log("P%u %s %u: press and release the physical P%u button you want to assign.",
                        step / 4 + 1, pairingLeds_ ? "LED" : "button", step % 4 + 1, step / 4 + 1);
      return;
    }
    if (!mapping_.valid()) {
      diag_.console.log("Buttons awaiting assignment. Enter pair to assign button numbers.");
      return;
    }
    for (uint8_t bank = 0; bank < 2; ++bank) {
      const auto* assigned = mapping_.inputForLed + bank * 4;
      const auto* pins = board::kButtons + bank * 4;
      diag_.console.log("P%u buttons 1 through 4 use GPIOs %u, %u, %u, %u in that order.", bank + 1,
                        pins[assigned[0]], pins[assigned[1]], pins[assigned[2]], pins[assigned[3]]);
    }
  }

  bool freshNanoStatus(uint32_t now) const {
    return remoteStatus_ && uart_.link.online(now) && elapsed(now, remoteAt_) < config::kStatusFreshMs;
  }

  void reportLedMapping() {
    for (uint8_t bank = 0; bank < 2; ++bank) {
      const auto* buttons = ledMapping_.inputForLed + bank * 4;
      diag_.console.log("P%u LEDs 1 through 4 use buttons %u, %u, %u, %u.", bank + 1,
                        buttons[0] + 1, buttons[1] + 1, buttons[2] + 1, buttons[3] + 1);
    }
  }

  void updatePairing(uint32_t now, uint8_t pressed) {
    if (!pairing_.active()) return;
    const uint8_t step = pairing_.step();
    const uint8_t indicator = 1u << (step % 4);
    const bool ready = !pairingLeds_ || (step < 4 ? diag_.leds.appliedMask() == indicator
                                                  : freshNanoStatus(now) && remote_[6] == indicator);
    switch (pairing_.update(pressed, ready)) {
      case ButtonPairing::Event::None:
        return;
      case ButtonPairing::Event::Multiple:
        diag_.console.log("Release all buttons and choose one button.");
        return;
      case ButtonPairing::Event::WrongPlayer:
        diag_.console.log("Use one of the P%u buttons.", step / 4 + 1);
        return;
      case ButtonPairing::Event::Reused:
        diag_.console.log("That button is already assigned in this setup. Choose another.");
        return;
      case ButtonPairing::Event::Assigned:
        break;
    }
    const uint8_t input = pairing_.draft().inputForLed[step];
    if (pairingLeds_) {
      diag_.console.log("Assigned P%u LED %u to button %u.", step / 4 + 1, step % 4 + 1, input + 1);
    } else {
      diag_.console.log("Assigned P%u button %u to GPIO%u.", step / 4 + 1, step % 4 + 1,
                        board::kButtons[(step / 4) * 4 + input]);
    }
    if (pairing_.active()) {
      reportPairing();
      return;
    }
    if (pairingLeds_) {
      ledMapping_ = pairing_.draft();
      diag_.console.log(saveMapping(kLedMappingKey, ledMapping_) ? "All eight LED assignments saved."
                                                                 : "LED assignments active for this boot. Flash storage failed.");
      reportLedMapping();
    } else {
      mapping_ = pairing_.draft();
      diag_.console.log(saveMapping(kMappingKey, mapping_) ? "All eight assignments saved."
                                                           : "Assignments active for this boot. Flash storage failed.");
      reportPairing();
    }
  }

  void updateButtonLeds(uint32_t now) {
    uint8_t pressedMasks[2]{};
    for (uint8_t i = 0; i < 8; ++i) {
      auto& button = buttons_[i];
      if (button.update(pressed(i), now)) {
        diag_.console.log("P%u button %u (GPIO%u) %s%s", i / 4 + 1, i % 4 + 1, board::kButtons[i],
                          button.pressed() ? "PRESSED" : "RELEASED", button.passed() ? " | PASS" : "");
      }
      if (button.pressed()) pressedMasks[i / 4] |= 1u << (i % 4);
    }
    const uint8_t p1Buttons = mapping_.ledMask(0, pressedMasks[0]);
    const uint8_t p2Buttons = mapping_.ledMask(1, pressedMasks[1]);
    const uint8_t physicalPresses = pressedMasks[0] | (pressedMasks[1] << 4);
    const uint8_t numberedPresses = p1Buttons | (p2Buttons << 4);
    liveButtons_[0] = mapping_.valid() ? p1Buttons : pressedMasks[0];
    liveButtons_[1] = mapping_.valid() ? p2Buttons : pressedMasks[1];
    updatePairing(now, pairingLeds_ ? numberedPresses : physicalPresses);
    uint8_t localMask = 0, remoteMask = 0;
    if (!pairing_.active()) {
      localMask = ledMapping_.ledMask(0, p1Buttons);
      remoteMask = ledMapping_.ledMask(1, p2Buttons);
    } else if (pairingLeds_) {
      const uint8_t step = pairing_.step();
      const uint8_t indicator = 1u << (step % 4);
      if (step < 4) localMask = indicator;
      else remoteMask = indicator;
    }
    updateMenu(now, liveButtons_[1], pressedMasks[0] == 0);
    const uint8_t gameButtons[] = {p1Buttons, p2Buttons};
    if (!pairing_.active()) controlGame(now, gameButtons);
    if (raceActive_) {
      localMask = ledMapping_.ledMask(0, 1u << prompts_[0]);
      remoteMask = ledMapping_.ledMask(1, 1u << prompts_[1]);
    }
    diag_.leds.setLedMask(localMask, diag_.console);
    sendNanoLeds(now, remoteMask);
    const uint8_t state = screen_ != Screen::Motor || pairing_.active() || diag_.busy() || !mapping_.valid()
                              ? 0 : config::buttonDriveState(p1Buttons);
    const bool shouldSend = pendingButtonArm_ || state != lastButtonState_ ||
                            elapsed(now, buttonSentAt_) >= config::kLedUpdateMs;
    const bool buttonStateSent = shouldSend && uart_.link.online(now) &&
                                 uart_.link.send(Kind::P1Button, &state, 1);
    if (buttonStateSent) {
      lastButtonState_ = state;
      buttonSentAt_ = now;
    }
    if (pendingButtonArm_) {
      pendingButtonArm_ = false;
      if (state == 1 && buttonStateSent) requestButtonArm(now);
      else diag_.console.log("Release P1 buttons and finish diagnostics before arming.");
    }
  }

  void sendPlayerPanel(uint32_t now) {
    if (!uart_.link.online(now)) { sentPanel_ = false; return; }
    const uint8_t body[wire::PlayerPanel::kSize] = {
        uint8_t(pairing_.active() ? Screen::Setup : screen_), liveButtons_[1],
        uint8_t(raceActive_ ? prompts_[1] + 1 : 0),
        uint8_t(raceActive_ ? progress(1) : 0), uint8_t(screen_ == Screen::Play ? gameWinner_ : 0)};
    if (sentPanel_ && !memcmp(body, lastPanel_, sizeof(body)) &&
        elapsed(now, panelSentAt_) < config::kStatusPeriodMs) return;
    if (uart_.link.send(Kind::PlayerPanel, body, sizeof(body))) {
      memcpy(lastPanel_, body, sizeof(body));
      panelSentAt_ = now;
      sentPanel_ = true;
    }
  }

  void sendNanoLeds(uint32_t now, uint8_t mask) {
    if (!uart_.link.online(now)) {
      sentLedState_ = false;
      return;
    }
    if (sentLedState_ && mask == lastLedMask_ && elapsed(now, ledsSentAt_) < config::kLedUpdateMs) return;
    if (uart_.link.send(Kind::LedState, &mask, 1)) {
      sentLedState_ = true;
      lastLedMask_ = mask;
      ledsSentAt_ = now;
    }
  }

  void peerChanged(uint32_t now) {
    const uint32_t session = uart_.link.peerSession();
    if (peer_ == session) return;
    if (peer_) {
      const bool wasMoving = raceActive_ || gamePending_;
      clearMotionPermission(now, wasMoving ? "LINK LOST" : nullptr);
      diag_.console.log("Nano reboot/session change: motion permission cleared.");
    }
    peer_ = session;
    remoteStatus_ = false;
    sentPanel_ = false;
    ranges_[1] = {};
    waiting_ = false;
    sentLedState_ = false;
  }

  void receive(const wire::Frame& frame, uint32_t now) {
    peerChanged(now);
    if (!uart_.link.online(now)) return;
    RangeSample sample;
    if (frame.kind == Kind::Sample && waiting_ && wire::get16(frame.data + 5) == shotSeq_ &&
        elapsed(now, slotAt_) < config::kRemoteShotTimeoutMs && wire::unpackSample(frame, sample)) {
      sampleRange(1, sample, now);
      waiting_ = false;
    } else if (frame.kind == Kind::GameResult) {
      handleGameResult(frame, now);
    } else if (frame.kind == Kind::Status) {
      for (uint8_t i = 0; i < 5; ++i) if (frame.data[i] > uint8_t(Verdict::Fail)) return;
      if (frame.data[5] > 3 || (frame.data[6] > config::kLedMask && frame.data[6] != config::kLedSweepActive)) return;
      if (frame.data[7] > 100 || frame.data[7] % 25 || (frame.data[7] && frame.data[5] != 3)) return;
      memcpy(remote_, frame.data, sizeof(remote_));
      remoteStatus_ = true;
      remoteAt_ = now;
    }
  }

  void scheduleSonar(uint32_t now) {
    if (elapsed(now, slotAt_) < config::kSonarSlotMs) return;

    if (waiting_ && elapsed(now, slotAt_) < config::kRemoteShotTimeoutMs) return;
    if (ranges_[1].last.state != RangeState::None && elapsed(now, ranges_[1].receivedAt) < config::kSonarQuietMs) return;
    waiting_ = false;
    slotAt_ = now;
    if (nanoSlot_ && uart_.link.online(now)) waiting_ = uart_.link.send(Kind::SampleRequest, nullptr, 0, &shotSeq_);
    else if (!nanoSlot_) sonar_.start(now);
    nanoSlot_ = !nanoSlot_;
  }

  void reportLink(uint32_t now) {
    const bool online = uart_.link.online(now);
    if (online != wasOnline_) {
      if (!online) {
        const bool wasMoving = raceActive_ || gamePending_;
        clearMotionPermission(now, wasMoving ? "LINK LOST" : nullptr);
        diag_.console.log("Motion permission cleared after UART loss.");
      }
      wasOnline_ = online;
      diag_.linkStatus(uart_.link, now);
    }
    wire::Link::Receipt receipt{};
    if (uart_.link.takeReceipt(receipt)) {
      diag_.console.log("Nano %s %s: %s", receipt.kind == Kind::Stop ? "STOP" : "TEST", receipt.acked ? "PASS" : "FAIL",
                        receipt.acked ? "acknowledged" : "ACK timeout/session change; check Nano monitor");
    }
  }

  void status(uint32_t now) {
    diag_.status();
    reportPairing();
    for (uint8_t group = 0; group < 2; ++group) {
      char observed[5] = "----";
      bool all = true;
      for (uint8_t i = 0; i < 4; ++i) {
        if (buttons_[group * 4 + i].passed()) observed[i] = '1' + i;
        else all = false;
      }
      diag_.console.log("P%u buttons: %s | observed press/release [%s]", group + 1, label(all ? Verdict::Pass : Verdict::Manual), observed);
    }
    diag_.linkStatus(uart_.link, now);
    diag_.console.log("Node motion permission: %s", permit_ ? "allowed (Nano confirmation still required)" : "inhibited");
    ranges_[0].print(diag_.console, 1, now);
    if (ranges_[0].last.state == RangeState::Timeout) diag_.console.log("P1 sonar detail: %s", sonar_.timeoutDetail());
    ranges_[1].print(diag_.console, 2, now);
    if (freshNanoStatus(now)) {
      diag_.console.log("P2 OLED I2C: %s | screen: %s | LEDs: %s", label(Verdict(remote_[0])), label(Verdict(remote_[1])), label(Verdict(remote_[2])));
      diag_.console.log("Nano motor 1: %s | motor 2: %s | %s", label(Verdict(remote_[3])), label(Verdict(remote_[4])),
                        remote_[5] == 3 ? "P1 button armed" : remote_[5] == 2 ? "FAULT LATCHED" : remote_[5] == 1 ? "configured" : "locked");
    } else {
      diag_.console.log("P2 OLED, LEDs, motors: MANUAL CHECK (no current Nano report).");
    }
  }

  void cancelPairing() {
    if (!pairing_.active()) return;
    pairing_.cancel();
    diag_.console.log("Pairing canceled. Any saved assignments are active.");
  }

  void startPairing(uint32_t now, bool leds) {
    if (pairing_.active()) { reportPairing(); return; }
    if (diag_.leds.busy()) { gameNote_ = "WAIT FOR LED SWEEP"; return; }
    if (leds && !mapping_.valid()) { gameNote_ = "SET BUTTONS FIRST"; return; }
    stopMotion(now, nullptr);
    pairingLeds_ = leds;
    pairing_.start();
    reportPairing();
  }

  void pairCommand(const Console::Command& cmd, uint32_t now, bool leds) {
    const uint8_t args = leds ? 2 : 1;
    if (cmd.count == args) {
      startPairing(now, leds);
      if (gameNote_) diag_.console.log("%s", gameNote_);
    } else if (cmd.count == args + 1 && is(cmd, args, "cancel")) {
      cancelPairing();
    } else if (cmd.count == args + 1 && is(cmd, args, "status")) {
      if (pairing_.active() || !leds) reportPairing();
      else reportLedMapping();
    } else {
      diag_.console.log("Setup commands: pair or led pair, each with optional status or cancel.");
    }
  }

  void startTests(uint32_t now) {
    cancelPairing();
    clearMotionPermission(now, nullptr);
    screen_ = Screen::Test;
    resetButtons(now);
    diag_.start(now);
    if (!uart_.link.online(now) || !uart_.link.request(Kind::Test, now)) {
      diag_.console.log("P1 test started. Connect UART and re-run test, or run test locally on Nano.");
    } else {
      remoteStatus_ = false;
      diag_.console.log("Testing both boards; confirm P2 LEDs and OLED on the Nano console.");
    }
    diag_.console.log("Press and release all eight buttons; keep motor power off for these checks.");
  }

  void command(const Console::Command& cmd, uint32_t now) {
    if (cmd.count == 2 && is(cmd, 0, "button") && is(cmd, 1, "arm")) {
      if (raceActive_ || gamePending_) stopMotion(now, nullptr);
      screen_ = Screen::Motor;
      pendingButtonArm_ = true;
    } else if (is(cmd, 0, "pair")) {
      pairCommand(cmd, now, false);
    } else if (is(cmd, 0, "led") && is(cmd, 1, "pair")) {
      pairCommand(cmd, now, true);
    } else if (cmd.count == 1 && is(cmd, 0, "test")) {
      startTests(now);
    } else if (cmd.count == 1 && (is(cmd, 0, "stop") || is(cmd, 0, "!"))) {
      cancelPairing();
      stopMotion(now, nullptr);
      diag_.console.log("STOP: Nano stop requested; motion permission inhibited.");
    } else if (cmd.count == 2 && is(cmd, 0, "link") && is(cmd, 1, "resume")) {
      if (pairing_.active()) {
        diag_.console.log("Finish or cancel button pairing before allowing motor trials.");
        return;
      }
      permit_ = uart_.link.online(now);
      diag_.console.log(permit_ ? "Motion permission sent on next heartbeat; arm trials locally on Nano." : "Need a live two-way UART heartbeat.");
    } else if (cmd.count == 1 && is(cmd, 0, "range")) {
      cancelPairing();
      stopMotion(now, nullptr);
      screen_ = Screen::Debug;
      diag_.console.log("Live distance readings on the P1 OLED. Hold P2 button 4 for the menu.");
    } else if (cmd.count == 1 && is(cmd, 0, "status")) status(now);
    else if (!diag_.command(cmd)) {
      diag_.console.log("Commands: help | test | range | status | stream on/off | oled ok/fail | led <1-4> ok/fail");
      diag_.console.log("Standalone menu: hold P2 button 4 for one second. Motor: button arm.");
      diag_.console.log("Assignments: pair | led pair (add status or cancel)");
      diag_.console.log("Motor interlock: ! or stop | link resume (use Nano console to prepare/confirm a burst)");
    }
  }

  uint8_t lastButtonState_ = 0xff;
  uint32_t buttonSentAt_ = 0;
  Screen screen_ = Screen::Menu;
  Track tracks_[2];
  bool stableRange_[2]{};
  uint8_t liveButtons_[2]{}, previousGameButtons_[2]{}, prompts_[2]{};
  uint8_t gameLane_ = 0, jogLane_ = 0, gameWinner_ = 0;
  bool raceActive_ = false, gamePending_ = false, gameSent_ = false;
  uint16_t gameSeq_ = 0;
  uint32_t gameSentAt_ = 0, gameFinishedAt_ = 0;
  const char* gameNote_ = nullptr;
  uint32_t menuPressedAt_ = 0;
  uint8_t menuButton_ = 0;
  bool menuHoldUsed_ = false, pendingButtonArm_ = false;
  Diagnostics diag_;
  Uart uart_{wire::Role::Node};
  Sonar sonar_;
  ButtonTracker buttons_[8];
  ButtonPairing pairing_;
  ButtonMapping mapping_;
  ButtonMapping ledMapping_;
  bool pairingLeds_ = false;
  RangeLog ranges_[2];
  uint32_t slotAt_ = 0, reportAt_ = 0, remoteAt_ = 0, peer_ = 0;
  uint32_t ledsSentAt_ = 0;
  uint16_t shotSeq_ = 0;
  uint8_t remote_[wire::kStatusSize]{};
  uint8_t lastLedMask_ = 0;
  bool sentLedState_ = false, sentPanel_ = false;
  uint8_t lastPanel_[wire::PlayerPanel::kSize]{};
  uint32_t panelSentAt_ = 0;
  bool nanoSlot_ = false, waiting_ = false, remoteStatus_ = false, permit_ = false, wasOnline_ = false;
};

Controller controller;
}

void setup() { controller.begin(); }
void loop() { controller.tick(); }
