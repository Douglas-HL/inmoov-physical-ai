import cv2
import math
import numpy as np
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import mediapipe as mp

# ==========================================
# 1. CONEXÃO E MAPEAMENTO DO COPPELIASIM
# ==========================================
print("Conectando ao CoppeliaSim...")
client = RemoteAPIClient()
sim = client.getObject('sim')

# Mapeando todas as falanges (Base, Meio e Ponta) com os caminhos absolutos exatos
juntas_base = {
    'polegar': sim.getObject('/Palma/F0_J1'),
    'indicador': sim.getObject('/Palma/F1_J1'),
    'medio': sim.getObject('/Palma/F2_J1'),
    'anelar': sim.getObject('/Palma/F3_J1'),
    'mindinho': sim.getObject('/Palma/F4_J1')
}

juntas_meio = {
    'polegar': sim.getObject('/Palma/F0_J1/F0_base/F0_J2'),
    'indicador': sim.getObject('/Palma/F1_J1/F1_base/F1_J2'),
    'medio': sim.getObject('/Palma/F2_J1/F2_base/F2_J2'),
    'anelar': sim.getObject('/Palma/F3_J1/F3_base/F3_J2'),
    'mindinho': sim.getObject('/Palma/F4_J1/F4_base/F4_J2')
}

juntas_ponta = {
    'indicador': sim.getObject('/Palma/F1_J1/F1_base/F1_J2/F1_middle/F1_J3'),
    'medio': sim.getObject('/Palma/F2_J1/F2_base/F2_J2/F2_middle/F2_J3'),
    'anelar': sim.getObject('/Palma/F3_J1/F3_base/F3_J2/F3_middle/F3_J3'),
    'mindinho': sim.getObject('/Palma/F4_J1/F4_base/F4_J2/F4_middle/F4_J3')
}
print("Conectado! Iniciando Motor de Visão...")

# ==========================================
# 2. CONFIGURAÇÃO DO MEDIAPIPE
# ==========================================
mp_maos = mp.solutions.hands
mp_desenho = mp.solutions.drawing_utils
modelo_maos = mp_maos.Hands(max_num_hands=1, min_detection_confidence=0.7)

camera = cv2.VideoCapture(0)
cv2.namedWindow('InMoov - Physical AI', cv2.WINDOW_NORMAL)
cv2.resizeWindow('InMoov - Physical AI', 640, 480)

# ==========================================
# FUNÇÃO DE CINEMÁTICA ADAPTATIVA
# ==========================================
def traduz_para_angulo(ponta, base, pulso, limite_max_rad):
    dist_dedo = math.hypot(ponta.x - pulso.x, ponta.y - pulso.y)
    dist_palma = math.hypot(base.x - pulso.x, base.y - pulso.y)
    
    proporcao = dist_dedo / (dist_palma + 1e-6)
    proporcao_normalizada = (proporcao - 1.2) / (2.0 - 1.2)
    proporcao_normalizada = np.clip(proporcao_normalizada, 0.0, 1.0)
    
    angulo = (1.0 - proporcao_normalizada) * limite_max_rad
    return float(angulo)

# ==========================================
# 3. LOOP PRINCIPAL (GÊMEO DIGITAL)
# ==========================================
while camera.isOpened():
    sucesso, frame = camera.read()
    if not sucesso:
        break
        
    frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    resultados = modelo_maos.process(frame_rgb)
    
    # Estado Padrão (Mão Livre)
    perfil_atual = "LIVRE (Torque 100%)"
    cor_perfil = (0, 255, 0) # Verde
    limite_rad = 1.57 
    
    if resultados.multi_hand_landmarks:
        for mao_pontos in resultados.multi_hand_landmarks:
            mp_desenho.draw_landmarks(frame, mao_pontos, mp_maos.HAND_CONNECTIONS)
            
            pontos = mao_pontos.landmark
            pulso = pontos[0]
            
            # ----------------------------------------------------
            # GRASP PROFILES - MAQUINA DE ESTADOS
            # ----------------------------------------------------
            # 1. Mede a distância da pinça (polegar 4 e indicador 8)
            dist_pinca = math.hypot(pontos[8].x - pontos[4].x, pontos[8].y - pontos[4].y)
            pinca_ativa = dist_pinca < 0.08
            
            # 2. Verifica se cada dedo está aberto (esticado) ou fechado (recolhido)
            indic_aberto = math.hypot(pontos[8].x - pulso.x, pontos[8].y - pulso.y) > math.hypot(pontos[5].x - pulso.x, pontos[5].y - pulso.y)
            medio_aberto = math.hypot(pontos[12].x - pulso.x, pontos[12].y - pulso.y) > math.hypot(pontos[9].x - pulso.x, pontos[9].y - pulso.y)
            anelar_aberto = math.hypot(pontos[16].x - pulso.x, pontos[16].y - pulso.y) > math.hypot(pontos[13].x - pulso.x, pontos[13].y - pulso.y)
            mind_aberto = math.hypot(pontos[20].x - pulso.x, pontos[20].y - pulso.y) > math.hypot(pontos[17].x - pulso.x, pontos[17].y - pulso.y)
            
            # Distância entre a ponta do médio (12) e mindinho (20) para ver se os dedos estão juntos ou espalhados
            spread_dedos = math.hypot(pontos[20].x - pontos[12].x, pontos[20].y - pontos[12].y)
            
            # Distância do polegar (4) para a base do mindinho (17) para detectar o polegar na frente dos dedos
            polegar_cruzado = math.hypot(pontos[4].x - pontos[17].x, pontos[4].y - pontos[17].y) < 0.15
            
            # Quantidade de dedos recolhidos para diferenciar mão aberta de agarre
            dedos_fechados = sum([not indic_aberto, not medio_aberto, not anelar_aberto, not mind_aberto])

            # 3. Classificação Baseada nas Imagens Fornecidas
            if pinca_ativa and (medio_aberto or anelar_aberto or mind_aberto):
                # Modo Pinça (exige pelo menos um outro dedo levantado para não ser agarre)
                if spread_dedos < 0.12:
                    # Pinça leve: Indicador e polegar se tocando, demais dedos levantados e juntos
                    perfil_atual = "PINCA LEVE (Travado em 45)"
                    cor_perfil = (0, 255, 255) # Amarelo
                    limite_rad = 0.78
                else:
                    # Pinça forte: Indicador e polegar se tocando, demais dedos levantados e separados
                    perfil_atual = "PINCA FORTE (Torque 100%)"
                    cor_perfil = (0, 165, 255) # Laranja
                    limite_rad = 1.57
                    
            # ----------------------------------------------------
            # CINEMÁTICA E ATUAÇÃO NO COPPELIASIM
            # ----------------------------------------------------
            angulos = {
                'polegar': traduz_para_angulo(pontos[4], pontos[2], pulso, limite_rad), 
                'indicador': traduz_para_angulo(pontos[8], pontos[5], pulso, limite_rad),
                'medio': traduz_para_angulo(pontos[12], pontos[9], pulso, limite_rad),
                'anelar': traduz_para_angulo(pontos[16], pontos[13], pulso, limite_rad),
                'mindinho': traduz_para_angulo(pontos[20], pontos[17], pulso, limite_rad)
            }
            
            for dedo in ['polegar', 'indicador', 'medio', 'anelar', 'mindinho']:
                ang = angulos[dedo]
                sim.setJointPosition(juntas_base[dedo], ang)
                sim.setJointPosition(juntas_meio[dedo], ang)
                
                if dedo in juntas_ponta:
                    sim.setJointPosition(juntas_ponta[dedo], ang)
                
    # Interface HUD na câmera
    cv2.putText(frame, "PERFIL DE INTENCAO:", (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    cv2.putText(frame, perfil_atual, (15, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, cor_perfil, 2)

    cv2.imshow('InMoov - Physical AI', frame)
    
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

camera.release()
cv2.destroyAllWindows()