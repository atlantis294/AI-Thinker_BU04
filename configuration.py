#!/usr/bin/env python3
"""
Configuration d'un Tag AI-Thinker BU04 et de l'Ancre en mode PDOA
avec sortie USB activée (UserCmd=1) pour le radar Python.

Usage :
    python configuration.py            # configure le tag et l'ancre
    python configuration.py --check    # vérifie seulement (ne modifie rien)
"""
import argparse
import re
import sys
import time
import serial

# ----------------------------------------------------------------------------
# PARAMÈTRES À ADAPTER
# ----------------------------------------------------------------------------
ANCHOR_PORT = "/dev/ttyUSB0"   # port TTL de l'ancre
TAG_PORT = "/dev/ttyUSB1"      # port TTL du tag à configurer
BAUD = 115200

# Changez TAG_ID pour chaque nouveau tag (0 pour le 1er, 1 pour le 2e, 2 pour le 3e...)
TAG_ID = 1
TAG_SHORT_ADDR = f"{0x8834 + TAG_ID:04X}"  # 8834 pour ID=0, 8835 pour ID=1, 8836 pour ID=2...

TAG_CFG = f"AT+SETCFG={TAG_ID},0,1,1"
ADDTAG_SUFFIX = f"{TAG_SHORT_ADDR},1,64,0"
TAG_ID_FALLBACK = "0528009079800121"

BOOT_WAIT_S = 4.0
NOISE = "加入网络超时或者接收错误"


# ----------------------------------------------------------------------------
# OUTILS
# ----------------------------------------------------------------------------
def open_port(path):
    try:
        return serial.Serial(path, BAUD, timeout=0.2)
    except serial.SerialException as exc:
        sys.exit(
            f"Impossible d'ouvrir {path} : {exc}\n"
            "  - le port est-il déjà utilisé (script, moniteur série, VS Code) ?\n"
            "  - essayez : lsof " + path + "  et  sudo systemctl stop ModemManager\n"
            "  - votre utilisateur est-il dans le groupe dialout ?"
        )


def read_for(ser, seconds):
    """Lit tout ce qui arrive pendant `seconds` secondes, décodé en GBK."""
    end = time.time() + seconds
    raw = b""
    while time.time() < end:
        raw += ser.read(ser.in_waiting or 1)
    return raw.decode("gbk", errors="replace")


def clean(text):
    """Retire les lignes vides et le message de timeout répétitif."""
    return "\n".join(
        l.strip() for l in text.splitlines() if l.strip() and NOISE not in l
    )


def send(ser, cmd, wait=0.8):
    ser.reset_input_buffer()
    ser.write((cmd + "\r\n").encode())
    out = clean(read_for(ser, wait))
    print(f"  > {cmd}")
    for line in out.splitlines():
        print(f"      {line}")
    return out


def settle(ser, seconds=1.5):
    """Laisse passer un éventuel redémarrage déclenché à l'ouverture du port."""
    time.sleep(seconds)
    ser.reset_input_buffer()


def ask(ser, cmd, expect, tries=4, wait=0.8):
    """Renvoie la commande jusqu'à obtenir une réponse contenant `expect` (regex)."""
    out = ""
    for attempt in range(1, tries + 1):
        out = send(ser, cmd, wait)
        if re.search(expect, out):
            return out
        print(f"      (réponse inattendue, essai {attempt}/{tries})")
        time.sleep(0.4)
    return out


def banner(ser, seconds=BOOT_WAIT_S):
    """Attend le redémarrage et renvoie (texte propre, nb de timeouts)."""
    text = read_for(ser, seconds)
    return clean(text), text.count(NOISE)


def find_tag_uid(text):
    ids = re.findall(r"\b[0-9A-Fa-f]{15,16}\b", text)
    return ids[-1] if ids else None


# ----------------------------------------------------------------------------
# ÉTAPES
# ----------------------------------------------------------------------------
def ensure_anchor_ready(anchor):
    print("\n=== ANCRE : vérification PDOA et sortie USB (UserCmd=1) ===")
    ask(anchor, "AT", r"\bOK\b")
    mode = ask(anchor, "AT+GETUWBMODE", r"twr_pdoa_mode:\s*\d")
    cfg = ask(anchor, "AT+GETCFG", r"getcfg")
    pdoa_cfg = ask(anchor, "AT+PDOAGETCFG", r"tcfg")

    need_update = (
        "twr_pdoa_mode: 1" not in mode
        or "Role:1" not in cfg
        or "AncID:0" not in pdoa_cfg
        or "UserCmd:1" not in pdoa_cfg
        or "Net:1111" not in pdoa_cfg
    )

    if need_update:
        print("  -> Activation du mode PDOA, Net=1111 et UserCmd=1 sur l'Ancre...")
        ask(anchor, "AT+SETUWBMODE=1", r"\bOK\b")
        ask(anchor, "AT+SETCFG=0,1,1,1", r"\bOK\b")
        # 7 paramètres : Dlist=1, KList=1, Net=4369 (0x1111), AncID=0, Rate=100, Filter=1, UserCmd=1
        ask(anchor, "AT+PDOASETCFG=1,1,4369,0,100,1,1", r"\bOK\b")
        ask(anchor, "AT+SAVE", r"\bOK\b")
        banner(anchor)
        ask(anchor, "AT+PDOAGETCFG", r"tcfg")
    else:
        print("  -> Ancre déjà configurée (PDOA OK, Net=1111, AncID=0, UserCmd=1).")


def configure_tag(ser, cfg_cmd):
    print(f"\n=== TAG (ID={TAG_ID}, Addr=0x{TAG_SHORT_ADDR}) : configuration ===")
    ask(ser, "AT", r"\bOK\b")
    ask(ser, "AT+GETVER", r"getver")
    ask(ser, "AT+SETUWBMODE=1", r"\bOK\b")
    ask(ser, cfg_cmd, r"\bOK\b")
    ask(ser, "AT+SAVE", r"\bOK\b")
    text, noise = banner(ser)
    print(f"  (redémarrage du tag ; {noise} timeout(s))")
    return text


def pair_tag(anchor, tag_uid):
    print(f"\n=== ANCRE : enregistrement du tag (0x{TAG_SHORT_ADDR}) ===")
    klist = ask(anchor, "AT+GETKLIST", r"KList")
    if tag_uid.lstrip("0") in klist:
        print("  Tag déjà présent dans KList.")
        return
    ask(anchor, f"AT+ADDTAG={tag_uid},{ADDTAG_SUFFIX}", r"\bOK\b", wait=1.2)
    time.sleep(0.5)
    ask(anchor, "AT+SAVE", r"\bOK\b", wait=1.5)
    banner(anchor)
    ask(anchor, "AT+GETKLIST", r"KList")


def verify(anchor, tag):
    print("\n=== VÉRIFICATION ===")
    ok = True

    mode = ask(tag, "AT+GETUWBMODE", r"twr_pdoa_mode:\s*\d")
    cfg = ask(tag, "AT+GETCFG", r"getcfg")
    pdoa_cfg = ask(anchor, "AT+PDOAGETCFG", r"tcfg")

    good_mode = re.search(r"twr_pdoa_mode:\s*1", mode) is not None
    good_role = re.search(r"Role:\s*0\b", cfg) is not None
    good_id = re.search(rf"ID:\s*{TAG_ID}\b", cfg) is not None
    good_anc = re.search(r"AncID:\s*0\b", pdoa_cfg) is not None
    good_usercmd = re.search(r"UserCmd:\s*1\b", pdoa_cfg) is not None

    print(f"  -> TAG : mode PDOA {'OK' if good_mode else 'KO'}, "
          f"rôle {'OK' if good_role else 'KO'}, "
          f"ID={TAG_ID} {'OK' if good_id else 'KO'}")
    print(f"  -> ANCRE : AncID=0 {'OK' if good_anc else 'KO'}, "
          f"UserCmd=1 {'OK' if good_usercmd else 'KO'}")
    ok = ok and good_mode and good_role and good_id and good_anc and good_usercmd

    print("\n  Écoute du tag pendant 5 s...")
    _, noise = banner(tag, 5.0)
    if noise == 0:
        print("  SUCCÈS : Le tag communique avec l'ancre (0 timeout) !")
    else:
        print(f"  ! ATTENTION : {noise} message(s) de timeout reçus.")

    print("\nRésultat de la configuration :", "CONFORME" if ok else "À CORRIGER")
    return ok


def main():
    parser = argparse.ArgumentParser(description="Configuration d'un Tag BU04")
    parser.add_argument("--check", action="store_true",
                        help="vérifier seulement, sans rien modifier")
    args = parser.parse_args()

    anchor = open_port(ANCHOR_PORT)
    tag = open_port(TAG_PORT)
    print("Ports ouverts, attente du démarrage éventuel des modules...")
    settle(anchor)
    settle(tag)

    try:
        if not args.check:
            ensure_anchor_ready(anchor)
            tag_banner = configure_tag(tag, TAG_CFG)
            tag_uid = find_tag_uid(tag_banner or "") or TAG_ID_FALLBACK
            print(f"\nUID matériel du tag lu : {tag_uid}")
            pair_tag(anchor, tag_uid)
        verify(anchor, tag)
    except serial.SerialException as exc:
        sys.exit(f"Erreur série : {exc}\n"
                 "Le port a peut-être été déconnecté pendant le redémarrage du module.")
    finally:
        anchor.close()
        tag.close()


if __name__ == "__main__":
    main()
