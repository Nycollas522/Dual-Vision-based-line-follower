#include "Feedback.h"

#include "Config.h"

void Feedback::begin() {
  // BUZZER ATIVO (26/09/2026): tem oscilador proprio e so precisa de
  // nivel ALTO enquanto deve tocar. O firmware usava tone(), que manda
  // uma onda quadrada de 900-3000 Hz -- num buzzer ativo isso liga e
  // desliga rapido demais para o oscilador dele pegar, e ele ficava mudo.
  // Alem disso tone() usava o canal LEDC 0, o mesmo do servo, e cada
  // comando de servo do Pi apagava o bipe. Agora e so digitalWrite: sem
  // PWM, sem canal LEDC, sem conflito com o servo.
  pinMode(Config::BUZZER, OUTPUT);
  digitalWrite(Config::BUZZER, LOW);
  // Forca PADRAO do pino (~20 mA): a maxima (~40 mA) deixava o bipe
  // alto demais. O "buzzer mudo" de 26/09/2026 era mau contato, nao
  // falta de corrente.

  setRgb(0, 0, 0);
  // Teste do buzzer toda vez que o ESP32 liga.
  play(Som::BOOT);
}

void Feedback::set(LedState state) {
  // So troca o estado. Os sons sao por EVENTO (play), nao por estado:
  // antes o STOPPED apitava em todo stop() -- inclusive na calibracao da
  // IMU e no STOP vindo do Pi -- e o som deixava de significar algo.
  _state = state;
}

void Feedback::play(Som som) {
  // Ritmos diferentes o bastante para reconhecer de ouvido (ms ligado).
  static const Nota BOOT_N[] = {{80}};
  static const Nota LINK_UP_N[] = {{60}, {250}};
  static const Nota LINK_DOWN_N[] = {{250}, {60}};
  static const Nota MODO_N[] = {{120}};
  static const Nota ARMOU_N[] = {{50}, {50}};
  static const Nota DESARMOU_N[] = {{220}};
  static const Nota PARADA_N[] = {{700}};
  static const Nota SALVOU_N[] = {{35}};
  static const Nota CLIQUE_N[] = {{12}};
  static const Nota ERRO_N[] = {{70}, {70}, {70}};
  static const Nota PEDIDO_PI_N[] = {{60}, {60}, {300}};

  const Nota* n = BOOT_N;
  uint8_t qtd = 1;
  switch (som) {
    case Som::BOOT: n = BOOT_N; qtd = 1; break;
    case Som::LINK_UP: n = LINK_UP_N; qtd = 2; break;
    case Som::LINK_DOWN: n = LINK_DOWN_N; qtd = 2; break;
    case Som::MODO: n = MODO_N; qtd = 1; break;
    case Som::ARMOU: n = ARMOU_N; qtd = 2; break;
    case Som::DESARMOU: n = DESARMOU_N; qtd = 1; break;
    case Som::PARADA: n = PARADA_N; qtd = 1; break;
    case Som::SALVOU: n = SALVOU_N; qtd = 1; break;
    case Som::CLIQUE: n = CLIQUE_N; qtd = 1; break;
    case Som::ERRO: n = ERRO_N; qtd = 3; break;
    case Som::PEDIDO_PI: n = PEDIDO_PI_N; qtd = 3; break;
  }
  // Um evento novo substitui o que estiver tocando: o mais recente e o
  // que o operador precisa ouvir.
  for (uint8_t i = 0; i < qtd && i < MAX_NOTAS; i++) {
    _notas[i] = n[i];
  }
  _nNotas = qtd;
  _proxima = 0;
  _proximaMs = millis();
}

void Feedback::setRgb(
  uint8_t red,
  uint8_t green,
  uint8_t blue
) {
  // RGB endereçável WS2812/SK6812.
  neopixelWrite(
    Config::RGB,
    red,
    green,
    blue
  );
}

void Feedback::beep(uint16_t durationMs) {
  digitalWrite(Config::BUZZER, HIGH);
  _desligaEm = millis() + durationMs;
  if (_desligaEm == 0) _desligaEm = 1;
}

void Feedback::update() {
  const uint32_t now = millis();

  if (now - _lastBlinkMs >= 250) {
    _lastBlinkMs = now;
    _blink = !_blink;
  }
  if (now - _lastSlowBlinkMs >= 700) {
    _lastSlowBlinkMs = now;
    _slowBlink = !_slowBlink;
  }

  // Desliga o bipe na hora.
  if (_desligaEm && (int32_t) (now - _desligaEm) >= 0) {
    digitalWrite(Config::BUZZER, LOW);
    _desligaEm = 0;
  }

  // Sequenciador: um bipe por vez, com pausa entre eles.
  if (_proxima < _nNotas && (int32_t) (now - _proximaMs) >= 0) {
    const Nota& nota = _notas[_proxima++];
    beep(nota.ms);
    _proximaMs = now + nota.ms + PAUSA_MS;
  }
  const bool tocando = _proxima < _nNotas;

  // Apito de presenca. O 1o bipe sai um periodo depois de armar: o ARMOU
  // (2 curtos) ja avisou na hora. Nao toca por cima de evento, da buzina
  // do Pi (BEEP) nem da bateria critica.
  if (_apitoAtivo && !_apitoAntes) _ultimoApitoMs = now;
  _apitoAntes = _apitoAtivo;
  if (_apitoAtivo && _state != LedState::BATTERY_CRITICAL && !tocando &&
      !_desligaEm && now - _ultimoApitoMs >= _apitoPeriodoMs) {
    beep(Config::APITO_MS);
    _ultimoApitoMs = now;
  }

  switch (_state) {
    case LedState::BOOT:
      setRgb(0, 0, _blink ? 25 : 0);
      break;

    case LedState::SEM_LINK:
      setRgb(0, 0, _slowBlink ? 25 : 0);
      break;

    case LedState::PARADO:
      setRgb(0, 0, 22);
      break;

    case LedState::SEGUIDOR:
      setRgb(0, _slowBlink ? 25 : 0, 0);
      break;

    case LedState::SEGUIDOR_ARMADO:
      setRgb(0, 28, 0);
      break;

    case LedState::RC:
      setRgb(0, 20, 20);
      break;

    case LedState::MENU:
      setRgb(20, 0, 20);
      break;

    case LedState::TEST:
      setRgb(_blink ? 20 : 0, 0, _blink ? 20 : 0);
      break;

    case LedState::BATTERY_LOW:
      setRgb(_slowBlink ? 28 : 0, _slowBlink ? 20 : 0, 0);
      if (now - _lastBatteryBeepMs >= 15000 && !tocando) {
        beep(100);
        _lastBatteryBeepMs = now;
      }
      break;

    case LedState::BATTERY_CRITICAL:
      setRgb(_blink ? 30 : 0, 0, 0);
      // Bipe DUPLO a cada 2 s: diferente de todo outro som do robo, para
      // ser reconhecido de longe sem olhar o OLED.
      if (now - _lastBatteryBeepMs >= 2000 && !tocando) {
        beep(150);
        _lastBatteryBeepMs = now;
        _segundoBipeMs = now + 280;
      }
      if (_segundoBipeMs && (int32_t) (now - _segundoBipeMs) >= 0) {
        beep(150);
        _segundoBipeMs = 0;
      }
      break;

    case LedState::STOPPED:
      setRgb(30, 0, 0);
      break;
  }
}
