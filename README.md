# InMoov Physical AI — Gêmeo Digital Teleoperado

Projeto da disciplina de **Elementos de Robótica (POLI-UPE)**.  
Gêmeo Digital da mão robótica InMoov no CoppeliaSim, teleoperado via visão computacional (MediaPipe) e comunicação ZeroMQ, com controle de torque por *Grasp Profiles*.

## Estrutura do Repositório
- `InMoov_Physical_AI/digital_twin_completo.py`: Script principal em Python (rastreamento via MediaPipe, cinemática multi-junta `J1/J2/J3`, máquina de estados de pinça e comunicação ZeroMQ).
- `robótica/montagem1.ttt`: Cena 3D completa da mão InMoov configurada no CoppeliaSim.
- `robótica/inmoov-handi2/`: Modelos 3D (`.stl`) das peças da mão InMoov utilizados na montagem.
- `requirements.txt`: Dependências Python necessárias para execução.

## Funcionalidades Implementadas
- Teleoperação em tempo real com geometria proporcional (imune à distância da câmera).
- Controle simultâneo das falanges (`J1`, `J2` e `J3`).
- **Grasp Profiles:**
  - **Pinça Leve (45° / 45% de torque):** Polegar e indicador unidos com os demais dedos levantados e juntos.
  - **Pinça Forte (90° / 100% de torque):** Polegar e indicador unidos com os demais dedos levantados e separados.

## Como Executar
1. Abra o arquivo `robótica/montagem1.ttt` no CoppeliaSim e mantenha a simulação **parada** (não clique em *Play*).
2. Instale as dependências:
   ```bash
   pip install -r requirements.txt

1. Execute o script principal:

    python InMoov_Physical_AI/digital_twin_completo.py

    ## Integração Física — Sim-to-Real (Branch `feat/integracao-mao-fisica`)
Os arquivos `InMoov_Physical_AI/inmoov_sim_to_real.py` e `firmware/inmoov_hand_firmware/inmoov_hand_firmware.ino` implementam a ponte Serial USB (115200 baud) para acionamento dos 5 servomotores com filtro exponencial (EMA) e calibração individual por dedo. O módulo foi validado em compilação e execução sem hardware, aguardando calibração mecânica e testes em bancada com o Arduino.