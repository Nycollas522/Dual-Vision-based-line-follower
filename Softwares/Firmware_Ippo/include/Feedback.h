#pragma once

#include <Arduino.h>

// LED RGB: UM estado por vez, escolhido por prioridade no loop() (ver
// ledDoEstado() em main.cpp). A tabela completa, com cores e o que cada
// uma significa, esta no README.md do firmware.
enum class LedState : uint8_t {
  BOOT,              // azul piscando rapido: ligando
  SEM_LINK,          // azul piscando devagar: esperando o Pi (pilha fora)
  PARADO,            // azul fixo: Pi no ar, modo PARADO
  SEGUIDOR,          // verde piscando devagar: SEGUIDOR, desarmado
  SEGUIDOR_ARMADO,   // verde fixo: SEGUIDOR armado (pode andar)
  RC,                // ciano fixo: modo RC (joystick)
  MENU,              // roxo fixo: editando um valor no menu
  TEST,              // roxo piscando: tela de teste aberta
  BATTERY_LOW,       // amarelo piscando: bateria baixa
  BATTERY_CRITICAL,  // vermelho piscando rapido: bateria critica
  STOPPED,           // vermelho fixo: parada de emergencia travada
};

// Sons por EVENTO. O buzzer e ATIVO (oscilador proprio, tom fixo):
// os eventos se distinguem pelo RITMO -- quantos bipes e de que
// duracao. Tabela no README.md do firmware.
enum class Som : uint8_t {
  BOOT,       // 1 curto
  LINK_UP,    // curto + longo: o Pi (pilha ROS) conectou
  LINK_DOWN,  // longo + curto: o Pi sumiu
  MODO,       // 1 medio: o Pi confirmou uma troca de modo
  ARMOU,      // 2 curtos rapidos: autonomia armada
  DESARMOU,   // 1 medio-longo: autonomia desarmada
  PARADA,     // 1 LONGO: parada de emergencia
  SALVOU,     // 1 curtissimo: configuracoes salvas / reset feito
  CLIQUE,     // estalo: botao reconhecido
  ERRO,       // 3 curtos: acao recusada
  PEDIDO_PI,  // curto, curto, longo: pedido a Raspberry enviado
};

class Feedback {
public:
  void begin();

  void set(LedState state);
  LedState state() const { return _state; }

  // Toca um evento. Nao bloqueia: as notas saem no update().
  void play(Som som);

  // Liga o buzzer por durationMs (sem bloquear).
  void beep(uint16_t durationMs);

  // Apito de presenca (ver APITO_DEFAULT_S em Config.h): periodoMs = 0
  // desliga; so toca com podeAndar.
  void setApito(uint32_t periodoMs, bool podeAndar) {
    _apitoPeriodoMs = periodoMs;
    _apitoAtivo = podeAndar && periodoMs > 0;
  }

  void update();

private:
  struct Nota {
    uint16_t ms;      // buzzer ligado
  };
  static constexpr uint8_t MAX_NOTAS = 4;
  static constexpr uint16_t PAUSA_MS = 90;   // silencio entre bipes

  uint32_t _desligaEm = 0;   // 0 = buzzer desligado

  LedState _state = LedState::BOOT;

  uint32_t _lastBlinkMs = 0;
  uint32_t _lastSlowBlinkMs = 0;
  uint32_t _lastBatteryBeepMs = 0;
  uint32_t _segundoBipeMs = 0;   // bipe duplo da bateria critica
  uint32_t _apitoPeriodoMs = 0;
  bool _apitoAtivo = false;
  bool _apitoAntes = false;
  uint32_t _ultimoApitoMs = 0;

  bool _blink = false;
  bool _slowBlink = false;

  // Sequenciador de notas.
  Nota _notas[MAX_NOTAS] = {};
  uint8_t _nNotas = 0;
  uint8_t _proxima = 0;
  uint32_t _proximaMs = 0;

  void setRgb(
    uint8_t red,
    uint8_t green,
    uint8_t blue
  );
};
