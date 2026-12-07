"""
Módulo de Gestión y Detección de Cámaras Web (USB / Integrada).
Maneja la búsqueda automática de cámaras USB, compatibilidad con múltiples backends
en Windows (DirectShow y Media Foundation) y conmutación en caliente (tecla V).
"""

from typing import List, Optional, Tuple
import cv2
import numpy as np


def _get_backends():
    import sys
    if sys.platform.startswith("win"):
        return [
            ("DirectShow", cv2.CAP_DSHOW),
            ("MediaFoundation", cv2.CAP_MSMF),
            ("Default", cv2.CAP_ANY),
        ]
    return [("Default", cv2.CAP_ANY)]


def open_camera(index: int, width: Optional[int] = None, height: Optional[int] = None) -> Tuple[Optional[cv2.VideoCapture], Optional[str]]:
    """
    Abre una cámara específica probando los backends disponibles (DirectShow, MSMF, Default)
    y verificando que entregue un fotograma real.
    Retorna (cap, nombre_backend) o (None, None).
    """
    for name, backend in _get_backends():
        cap = None
        try:
            cap = cv2.VideoCapture(index, backend)
            if cap and cap.isOpened():
                if width and height:
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
                ret, frame = cap.read()
                if ret and frame is not None:
                    return cap, name
                # Reintentar sin forzar resolución si se especificó una
                if width and height:
                    cap.release()
                    cap = cv2.VideoCapture(index, backend)
                    if cap and cap.isOpened():
                        ret, frame = cap.read()
                        if ret and frame is not None:
                            return cap, name
            if cap:
                cap.release()
        except Exception:
            if cap:
                try:
                    cap.release()
                except Exception:
                    pass
    return None, None


def test_camera_index(index: int) -> Tuple[bool, Optional[str], Tuple[int, int]]:
    """
    Verifica si una cámara responde en el índice dado probando diferentes backends.
    Retorna (disponible, backend_exitoso, (ancho, alto)).
    """
    cap, name = open_camera(index)
    if cap is not None:
        w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        cap.release()
        return True, name, (w, h)
    return False, None, (0, 0)


def list_available_cameras(max_indices: int = 5) -> List[dict]:
    """
    Escanea los puertos de cámara disponibles en la computadora.
    """
    found = []
    print("\n[Cámara] Buscando cámaras conectadas en el sistema...")
    for idx in range(max_indices):
        ok, backend, (w, h) = test_camera_index(idx)
        if ok:
            camera_type = "USB / Externa" if idx > 0 else "Cámara 0 (Principal/Integrada o USB)"
            print(f"  -> Cámara encontrada en Índice [{idx}]: {camera_type} ({w}x{h} vía {backend})")
            found.append({
                "index": idx,
                "backend": backend,
                "width": w,
                "height": h,
                "label": camera_type
            })

    if not found:
        print("[Cámara] No se encontraron cámaras activas en los índices probados.")
    return found


def open_usb_camera(target_index: Optional[int] = None) -> Tuple[Optional[cv2.VideoCapture], int]:
    """
    Abre la cámara USB deseada o detecta automáticamente la mejor opción.
    
    Lógica:
    - Si el usuario pasa un índice específico (ej. 1), intenta abrirlo.
    - Si target_index es None:
        1. Escanea las cámaras disponibles.
        2. Si hay 2 o más cámaras (ej. laptop con cámara interna + webcam USB conectada),
           selecciona preferentemente el índice 1 (la webcam USB).
        3. Si solo hay 1 cámara (ej. PC de escritorio con webcam USB en puerto 0), selecciona el índice 0.
        4. Si falla, intenta con los demás índices disponibles.
    
    Retorna:
        (cap, selected_index)
    """
    available = list_available_cameras()

    # Si se especificó un índice pero no está o queremos forzarlo
    if target_index is not None:
        chosen_idx = target_index
    else:
        if len(available) >= 2:
            # En laptops, el índice 0 suele ser la interna y el índice 1 es la cámara USB
            print("\n[Cámara USB] Se detectaron múltiples cámaras. Seleccionando la cámara USB (Índice 1)...")
            chosen_idx = 1
        elif len(available) == 1:
            chosen_idx = available[0]["index"]
            print(f"\n[Cámara USB] Seleccionando cámara disponible en Índice {chosen_idx}...")
        else:
            print("\n[Aviso] No se detectaron cámaras conectadas por USB. Intentando índice 0 por defecto...")
            chosen_idx = 0

    # Intentar abrir la cámara elegida con todos los backends disponibles
    cap, backend_name = open_camera(chosen_idx, width=1280, height=720)
    if cap is not None:
        actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        print(f"[Cámara USB] Cámara [{chosen_idx}] conectada con éxito ({backend_name}). Resolución: {actual_w}x{actual_h}\n")
        return cap, chosen_idx

    # Si falló la cámara preferida pero hay otras disponibles, intentar con la primera que funcione
    for cam in available:
        alt_idx = cam["index"]
        if alt_idx == chosen_idx:
            continue
        print(f"[Cámara] Intentando con cámara alternativa en Índice [{alt_idx}]...")
        cap, backend_name = open_camera(alt_idx)
        if cap is not None:
            print(f"[Cámara] Conectado exitosamente a Índice [{alt_idx}] ({backend_name})\n")
            return cap, alt_idx

    return None, chosen_idx


if __name__ == "__main__":
    cams = list_available_cameras()
    cap, current_idx = open_usb_camera()
    if cap is None:
        print("[Error] No se pudo abrir ninguna cámara. Verifica conexión y permisos en Windows.")
    else:
        print("Vista previa activa. Presiona 'v' para cambiar de cámara o 'q' para salir.")
        cam_indices = [c["index"] for c in cams] or [current_idx]
        while True:
            ret, frame = cap.read()
            if not ret or frame is None:
                continue
            cv2.putText(
                frame,
                f"Camara [{current_idx}] - 'v' cambiar | 'q' salir",
                (10, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (0, 255, 0),
                2,
            )
            cv2.imshow("Camera Manager - Vista Previa", frame)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            elif key == ord("v") and len(cam_indices) > 1:
                pos = cam_indices.index(current_idx) if current_idx in cam_indices else 0
                next_idx = cam_indices[(pos + 1) % len(cam_indices)]
                new_cap, _ = open_camera(next_idx)
                if new_cap is not None:
                    cap.release()
                    cap = new_cap
                    current_idx = next_idx
        cap.release()
        cv2.destroyAllWindows()
