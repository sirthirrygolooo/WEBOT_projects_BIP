"""marche_pas_zbi controller."""

from controller import Robot, DistanceSensor, Motor

TIME_STEP = 64

ATTENTION_RUPTEUR = 6.28

# ptit robot
robot = Robot()

# capteurs proximité
# ps = []
# psNames = [
#     'ps0', 'ps1', 'ps2', 'ps3',
#     'ps4', 'ps5', 'ps6', 'ps7'
# ]

# for i in range(len(psNames)):
#     print("--------------------------------")
#     print(f"[INFO] Initialisation PS : {psNames[i]}")
#     ps.append(robot.getDevice(psNames[i]))
#     ps[i].enable(TIME_STEP)
# print("--------------------------------")

# Faudra que j'implémente la détection d'obstacle plus tard

gs = []
gsNames=  ['gs0', 'gs1', 'gs2']

for i in range(len(gsNames)):
    print("--------------------------------")
    print(f"[INFO] Initialisation GS : {gsNames[i]}")
    gs.append(robot.getDevice(gsNames[i]))
    gs[i].enable(TIME_STEP)
print("--------------------------------")

print("[INFO] Initialisation moteurs")
leftMotor = robot.getDevice('left wheel motor')
rightMotor = robot.getDevice('right wheel motor')

leftMotor.setPosition(float('inf'))
rightMotor.setPosition(float('inf'))
leftMotor.setVelocity(0.0)
rightMotor.setVelocity(0.0)
print("[INFO] Moteurs initialisés")

while robot.step(TIME_STEP) != -1:

    gsValues = []
    for i in range(3):
        gsValues.append(gs[i].getValue())

    line_right = gsValues[0]
    line_middle = gsValues[1]
    line_left = gsValues[2]

    vitG  = 0.5 * ATTENTION_RUPTEUR
    vitD = 0.5 * ATTENTION_RUPTEUR

    match (line_left < 700, line_middle < 700, line_right < 700):
        case (False, False, False):
            # print("[DEBUG] PAS DE LIGNE DETECTEE")
            vitG = 0.0
            vitD = 0.0
        case (False, False, True):
            vitG = 0.0
            vitD = 0.5 * ATTENTION_RUPTEUR
        case (False, True, False):
            vitG = 0.5 * ATTENTION_RUPTEUR
            vitD = 0.5 * ATTENTION_RUPTEUR
        case (False, True, True):
            vitG = 0.2 * ATTENTION_RUPTEUR
            vitD = 0.5 * ATTENTION_RUPTEUR
        case (True, False, False):
            vitG = 0.5 * ATTENTION_RUPTEUR
            vitD = 0.0
        case (True, False, True):
            vitG = 0.5 * ATTENTION_RUPTEUR
            vitD = 0.5 * ATTENTION_RUPTEUR
        case (True, True, False):
            vitG = 0.5 * ATTENTION_RUPTEUR
            vitD = 0.2 * ATTENTION_RUPTEUR
        case (True, True, True):
            # print("[DEBUG] AZIMUT BRUTAL FULL DETECTION")
            # en 1.0* vit max ça tabasse un peu c'est pas fluide
            vitG = 0.8 * ATTENTION_RUPTEUR
            vitD = 0.8 * ATTENTION_RUPTEUR
    leftMotor.setVelocity(vitG)
    rightMotor.setVelocity(vitD)
    # print(f"[DEBUG] vitG: {vitG}, vitD: {vitD}")