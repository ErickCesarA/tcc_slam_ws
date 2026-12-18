"""Guarda de consistencia Nav2, usando apenas TF estimada (nunca ground truth).

A tolerancia corresponde a 0.20 m do goal checker + 0.15 m do
planejador + 0.05 m de margem temporal/numerica. Nao redefine a
tolerancia fisica de avaliacao (0.20 m), nem altera o goal checker.
"""
import math

TOLERANCIA_CONSISTENCIA_M = 0.40
IDADE_TF_MAX_S = 1.0


def verificar_chegada(x, y, tf_x, tf_y, stamp_s, now_s):
    """Retorna evidencia serializavel e motivo quando o SUCCESS e incoerente."""
    if not all(math.isfinite(v) for v in (x,y,tf_x,tf_y,stamp_s,now_s)):
        return False, {"reason": "TF/objetivo nao finito"}
    d=math.hypot(x-tf_x,y-tf_y)
    age=now_s-stamp_s
    evidence={"distancia_estimada_m":d,"tolerancia_consistencia_m":TOLERANCIA_CONSISTENCIA_M,
              "pose_estimada_x":tf_x,"pose_estimada_y":tf_y,
              "idade_tf_s":age,"x":x,"y":y}
    if abs(age)>IDADE_TF_MAX_S or stamp_s<=0:
        return False,{**evidence,"reason":"TF de chegada ausente/desatualizada"}
    if d>TOLERANCIA_CONSISTENCIA_M:
        return False,{**evidence,"reason":"Nav2 sucesso fora da tolerancia na pose estimada"}
    return True,evidence


def validar_tf_chegada(node, buffer, frame, base, x, y):
    from rclpy.time import Time
    from tf2_ros import TransformException
    try:
        tr=buffer.lookup_transform(frame,base,Time())
    except TransformException as exc:
        return False,{"reason":f"TF indisponivel no resultado Nav2: {exc}","x":x,"y":y}
    stamp=tr.header.stamp.sec+tr.header.stamp.nanosec/1e9
    return verificar_chegada(x,y,tr.transform.translation.x,tr.transform.translation.y,
                             stamp,node.get_clock().now().nanoseconds/1e9)
