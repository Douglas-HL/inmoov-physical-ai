import math
import time
import cv2
import mediapipe as mp
import numpy as np

# ==============================================================================
# CONFIGURAÇÕES GERAIS (MODO SIM-TO-REAL)
# ==============================================================================
USAR_COPPELIA = False          # True: sincroniza com CoppeliaSim (simulação em Stop)
USAR_MAO_FISICA = True        # True: envia comandos via Serial para a mão impressa

PORTA_SERIAL = "COM3"         # Windows: "COM3", "COM4"... | Linux: "/dev/ttyUSB0"
BAUD_RATE = 115200
INTERVALO_SERIAL_S = 0.035    # ~28 Hz (evita travar o buffer serial e trepidar servos)
ALPHA_FILTRO = 0.35           # Suavização EMA (0.1 = muito suave / 1.0 = sem filtro)

# Calibração individual dos 5 servos da mão física (em graus: 0 a 180)
# Ajuste 'aberto' e 'fechado' na bancada sem forçar os fios ou molas de retorno.
# Se um servo puxar invertido, basta trocar os valores (ex.: aberto=180, fechado=20).
CALIBRACAO_SERVOS = {
    "polegar":   {"aberto": 10,  "fechado": 150},
    "indicador": {"aberto": 10,  "fechado": 160},
    "medio":     {"aberto": 10,  "fechado": 160},
    "anelar":    {"aberto": 10,  "fechado": 160},
    "mindinho":  {"aberto": 10,  "fechado": 160},
}

ORDEM_DEDOS = ["polegar", "indicador", "medio", "anelar", "mindinho"]
MAX_RAD_NOMINAL = 1.57  # 90° em radianos (referência de curso máximo do Gêmeo Digital)

# ==============================================================================
# INICIALIZAÇÃO DO COPPELIASIM (OPCIONAL / PARALELO)
# ==============================================================================
sim = None
juntas_base, juntas_meio, juntas_ponta = {}, {}, {}

if USAR_COPPELIA:
    try:
        from coppeliasim_zmqremoteapi_client import RemoteAPIClient

        print("[CoppeliaSim] Conectando via ZeroMQ...")
        client = RemoteAPIClient()
        sim = client.require("sim")

        juntas_base = {
            "polegar":   sim.getObject("/Palma/F0_J1"),
            "indicador": sim.getObject("/Palma/F1_J1"),
            "medio":     sim.getObject("/Palma/F2_J1"),
            "anelar":    sim.getObject("/Palma/F3_J1"),
            "mindinho":  sim.getObject("/Palma/F4_J1"),
        }
        juntas_meio = {
            "polegar":   sim.getObject("/Palma/F0_J1/F0_base/F0_J2"),
            "indicador": sim.getObject("/Palma/F1_J1/F1_base/F1_J2"),
            "medio":     sim.getObject("/Palma/F2_J1/F2_base/F2_J2"),
            "anelar":    sim.getObject("/Palma/F3_J1/F3_base/F3_J2"),
            "mindinho":  sim.getObject("/Palma/F4_J1/F4_base/F4_J2"),
        }
        juntas_ponta = {
            "indicador": sim.getObject("/Palma/F1_J1/F1_base/F1_J2/F1_middle/F1_J3"),
            "medio":     sim.getObject("/Palma/F2_J1/F2_base/F2_J2/F2_middle/F2_J3"),
            "anelar":    sim.getObject("/Palma/F3_J1/F3_base/F3_J2/F3_middle/F3_J3"),
            "mindinho":  sim.getObject("/Palma/F4_J1/F4_base/F4_J2/F4_middle/F4_J3"),
        }
        print("[CoppeliaSim] Conectado e 14 juntas mapeadas.")
    except Exception as e:
        print(f"[CoppeliaSim] Aviso: não foi possível conectar ({e}). Seguindo sem simulador.")
        sim = None

# ==============================================================================
# INICIALIZAÇÃO DA PORTA SERIAL (MÃO FÍSICA)
# ==============================================================================
conexao_serial = None

if USAR_MAO_FISICA:
    try:
        import serial

        print(f"[Serial] Abrindo {PORTA_SERIAL} a {BAUD_RATE} baud...")
        conexao_serial = serial.Serial(PORTA_SERIAL, BAUD_RATE, timeout=0.05)
        time.sleep(2.0)  # Aguarda o reset automático do Arduino/ESP32 ao abrir a USB
        print("[Serial] Microcontrolador conectado.")
    except Exception as e:
        print(f"[Serial] Aviso: não foi possível abrir {PORTA_SERIAL} ({e}).")
        conexao_serial = None

# ==============================================================================
# FUNÇÕES DE CINEMÁTICA ADAPTATIVA (CAMADA 1) E CONVERSÃO SIM-TO-REAL
# ==============================================================================
def dist_2d(lm1, lm2) -> float:
    """Distância euclidiana 2D no plano (x, y), ignorando ruído monocular do eixo z."""
    return math.hypot(lm1.x - lm2.x, lm1.y - lm2.y)


def traduz_para_angulo(ponta, base, pulso, limite_max_rad: float) -> float:
    """
    Geometria proporcional 2D imune à distância da câmera:
    retorna ângulo articular em radianos entre 0 (estendido) e limite_max_rad (flexionado).
    """
    dist_dedo = dist_2d(ponta, pulso)
    dist_palma = dist_2d(base, pulso)
    proporcao = dist_dedo / (dist_palma + 1e-6)

    proporcao_norm = float(np.clip((proporcao - 1.2) / (2.0 - 1.2), 0.0, 1.0))
    return (1.0 - proporcao_norm) * limite_max_rad


def rad_para_servo_graus(dedo: str, ang_rad: float) -> int:
    """Mapeia radianos [0, 1.57] para o intervalo calibrado do servo físico."""
    fator = float(np.clip(ang_rad / MAX_RAD_NOMINAL, 0.0, 1.0))
    cfg = CALIBRACAO_SERVOS[dedo]
    graus = cfg["aberto"] + fator * (cfg["fechado"] - cfg["aberto"])
    return int(round(np.clip(graus, 0, 180)))


# ==============================================================================
# MOTOR DE VISÃO COMPUTACIONAL (MEDIAPIPE HANDS) E LOOP PRINCIPAL
# ==============================================================================
mp_hands = mp.solutions.hands
mp_draw = mp.solutions.drawing_utils

hands = mp_hands.Hands(
    static_image_mode=False,
    max_num_hands=1,
    min_detection_confidence=0.7,
    min_tracking_confidence=0.7,
)

cap = cv2.VideoCapture(0)
if not cap.isOpened():
    raise RuntimeError("Não foi possível acessar a webcam (índice 0).")

angulos_filtrados = {d: 0.0 for d in ORDEM_DEDOS}
ultimo_envio_serial = 0.0
ultimos_graus_enviados = None

print("[Sistema] InMoov Physical AI (Sim-to-Real) iniciado. Pressione 'q' para sair.")

try:
    while True:
        ok, frame = cap.read()
        if not ok:
            continue

        frame = cv2.flip(frame, 1)
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        resultado = hands.process(rgb)

        perfil_texto = "AGUARDANDO MAO..."
        cor_hud = (200, 200, 200)
        graus_servos = {d: CALIBRACAO_SERVOS[d]["aberto"] for d in ORDEM_DEDOS}

        if resultado.multi_hand_landmarks:
            hand_lm = resultado.multi_hand_landmarks[0]
            mp_draw.draw_landmarks(frame, hand_lm, mp_hands.HAND_CONNECTIONS)
            lm = hand_lm.landmark
            pulso = lm[0]

            # ------------------------------------------------------------------
            # CAMADA 2: INTELIGÊNCIA COGNITIVA (GRASP PROFILES + OCLUSÃO)
            # ------------------------------------------------------------------
            dist_pinca = dist_2d(lm[4], lm[8])

            medio_estendido = dist_2d(lm[12], pulso) > dist_2d(lm[9], pulso)
            anelar_estendido = dist_2d(lm[16], pulso) > dist_2d(lm[13], pulso)
            mindinho_estendido = dist_2d(lm[20], pulso) > dist_2d(lm[17], pulso)
            auxiliares_levantados = medio_estendido and anelar_estendido and mindinho_estendido

            spread_dedos = dist_2d(lm[12], lm[20])

            if dist_pinca < 0.08 and auxiliares_levantados:
                if spread_dedos < 0.12:
                    limite_rad = 0.78  # 45° — Trava delicada (Tato via Software)
                    perfil_texto = "PINCA LEVE (Trava 45%)"
                    cor_hud = (0, 255, 255)   # Amarelo
                else:
                    limite_rad = 1.57  # 90° — Torque total
                    perfil_texto = "PINCA FORTE (Torque 100%)"
                    cor_hud = (0, 165, 255)   # Laranja
            else:
                limite_rad = 1.57      # 90° — Movimento livre
                perfil_texto = "LIVRE (Torque 100%)"
                cor_hud = (0, 255, 0)         # Verde

            # ------------------------------------------------------------------
            # CAMADA 1: CINEMÁTICA ADAPTATIVA + FILTRO DE SUAVIZAÇÃO (EMA)
            # ------------------------------------------------------------------
            mapa_landmarks = {
                "polegar":   (lm[4],  lm[2]),
                "indicador": (lm[8],  lm[5]),
                "medio":     (lm[12], lm[9]),
                "anelar":    (lm[16], lm[13]),
                "mindinho":  (lm[20], lm[17]),
            }

            for dedo in ORDEM_DEDOS:
                ponta, base = mapa_landmarks[dedo]
                ang_bruto = traduz_para_angulo(ponta, base, pulso, limite_rad)
                angulos_filtrados[dedo] = (
                    ALPHA_FILTRO * ang_bruto
                    + (1.0 - ALPHA_FILTRO) * angulos_filtrados[dedo]
                )
                graus_servos[dedo] = rad_para_servo_graus(dedo, angulos_filtrados[dedo])

            # ------------------------------------------------------------------
            # ATUAÇÃO 1: GÊMEO DIGITAL (COPPELIASIM — 14 JUNTAS)
            # ------------------------------------------------------------------
            if sim is not None:
                for dedo in ORDEM_DEDOS:
                    ang = angulos_filtrados[dedo]
                    sim.setJointPosition(juntas_base[dedo], ang)
                    sim.setJointPosition(juntas_meio[dedo], ang)
                    if dedo in juntas_ponta:
                        sim.setJointPosition(juntas_ponta[dedo], ang)

            # ------------------------------------------------------------------
            # ATUAÇÃO 2: MÃO FÍSICA (SERIAL USB — 5 SERVOS)
            # ------------------------------------------------------------------
            agora = time.monotonic()
            if conexao_serial is not None and (agora - ultimo_envio_serial) >= INTERVALO_SERIAL_S:
                valores = [graus_servos[d] for d in ORDEM_DEDOS]
                # Envia se for a primeira vez ou se algum servo mudou >= 2 graus
                if ultimos_graus_enviados is None or any(
                    abs(a - b) >= 2 for a, b in zip(valores, ultimos_graus_enviados)
                ):
                    pacote = f"<{','.join(str(v) for v in valores)}>\n"
                    conexao_serial.write(pacote.encode("ascii"))
                    ultimos_graus_enviados = valores
                    ultimo_envio_serial = agora

        # ----------------------------------------------------------------------
        # HUD DE TELEMETRIA (PERFIL + ÂNGULOS DOS SERVOS)
        # ----------------------------------------------------------------------
        cv2.rectangle(frame, (0, 0), (frame.shape[1], 82), (20, 20, 20), -1)
        cv2.putText(
            frame, "PERFIL DE INTENCAO:", (12, 22),
            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (220, 220, 220), 1, cv2.LINE_AA
        )
        cv2.putText(
            frame, perfil_texto, (12, 48),
            cv2.FONT_HERSHEY_SIMPLEX, 0.72, cor_hud, 2, cv2.LINE_AA
        )

        status_hw = (
            f"SERVOS [P:{graus_servos['polegar']} I:{graus_servos['indicador']} "
            f"M:{graus_servos['medio']} A:{graus_servos['anelar']} Mi:{graus_servos['mindinho']}]"
        )
        cv2.putText(
            frame, status_hw, (12, 72),
            cv2.FONT_HERSHEY_SIMPLEX, 0.48, (180, 220, 255), 1, cv2.LINE_AA
        )

        cv2.imshow("InMoov - Physical AI (Sim-to-Real)", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

finally:
    # Ao encerrar, retorna a mão física suavemente para a posição aberta de segurança
    if conexao_serial is not None:
        abertos = [CALIBRACAO_SERVOS[d]["aberto"] for d in ORDEM_DEDOS]
        conexao_serial.write(f"<{','.join(str(v) for v in abertos)}>\n".encode("ascii"))
        time.sleep(0.1)
        conexao_serial.close()

    cap.release()
    hands.close()
    cv2.destroyAllWindows()
    print("[Sistema] Encerrado com segurança.")