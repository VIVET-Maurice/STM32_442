#!/usr/bin/env python3
"""
proxy_owm.py  –  Proxy HTTP local pour STM32 → OpenWeatherMap
==============================================================
Lance ce script sur le PC AVANT de démarrer la carte :

    python proxy_owm.py

La STM32 se connecte à 192.168.137.1:8080 (local, pas de NAT),
le PC relaie la requête vers api.openweathermap.org et renvoie
la réponse JSON intacte.

Pré-requis : Python 3.6+  (aucune lib externe)
"""
import socket
import http.client
import threading

LISTEN_HOST = "0.0.0.0"
LISTEN_PORT  = 8080
OWM_HOST     = "api.openweathermap.org"
OWM_PORT     = 80


def handle_client(client_sock, addr):
    try:
        # ── Réception de la requête HTTP de la STM32 ──
        client_sock.settimeout(15)
        data = b""
        while b"\r\n\r\n" not in data:
            chunk = client_sock.recv(2048)
            if not chunk:
                break
            data += chunk

        if not data:
            return

        # ── Parse la première ligne : "GET /data/2.5/... HTTP/1.0" ──
        first_line = data.split(b"\r\n")[0].decode(errors="replace")
        parts = first_line.split(" ")
        method = parts[0] if len(parts) > 0 else "GET"
        path   = parts[1] if len(parts) > 1 else "/"

        print(f"[STM32 {addr[0]}]  {method} {path}")

        # ── Relais vers OWM ──
        conn = http.client.HTTPConnection(OWM_HOST, OWM_PORT, timeout=20)
        conn.request(method, path, headers={
            "Host":       OWM_HOST,
            "Connection": "close",
            "Accept":     "*/*",
        })
        resp = conn.getresponse()
        body = resp.read()
        conn.close()

        print(f"  → OWM réponse : HTTP {resp.status}  ({len(body)} octets)")

        # ── Réponse vers la STM32 (HTTP/1.0 sans chunked) ──
        header  = f"HTTP/1.0 {resp.status} {resp.reason}\r\n"
        header += f"Content-Length: {len(body)}\r\n"
        header += "Content-Type: application/json; charset=utf-8\r\n"
        header += "Connection: close\r\n"
        header += "\r\n"

        client_sock.sendall(header.encode() + body)

    except Exception as exc:
        print(f"  [ERREUR] {exc}")
    finally:
        try:
            client_sock.close()
        except Exception:
            pass


def main():
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((LISTEN_HOST, LISTEN_PORT))
    srv.listen(8)
    print("=" * 60)
    print(f"  Proxy OWM actif  →  écoute sur :{LISTEN_PORT}")
    print(f"  Cible OWM        →  {OWM_HOST}:{OWM_PORT}")
    print(f"  STM32 doit se connecter à  192.168.137.1:{LISTEN_PORT}")
    print("=" * 60)
    while True:
        client, addr = srv.accept()
        t = threading.Thread(target=handle_client, args=(client, addr), daemon=True)
        t.start()


if __name__ == "__main__":
    main()
