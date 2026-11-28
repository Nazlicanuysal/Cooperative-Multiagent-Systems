"""fleet_web_ui saf yardımcıları: PNG kodlayıcı ve sayfa dosyası."""

import struct
import zlib

from fleet_manager.fleet_web_ui import CHARGER, load_page, png_rgba, STATIONS


def test_png_rgba_is_valid_png():
    rows = [b'\x00\x00\x00\xff\xff\xff\xff\xff', b'\x11\x22\x33\xff\x44\x55\x66\xff']
    png = png_rgba(2, 2, rows)
    assert png[:8] == b'\x89PNG\r\n\x1a\n'
    length, kind = struct.unpack('>I4s', png[8:16])
    assert kind == b'IHDR' and struct.unpack('>II', png[16:24]) == (2, 2)
    idat_start = png.index(b'IDAT') + 4
    idat_len = struct.unpack('>I', png[idat_start - 8:idat_start - 4])[0]
    raw = zlib.decompress(png[idat_start:idat_start + idat_len])
    assert raw == b'\x00' + rows[0] + b'\x00' + rows[1]


def test_page_contains_all_panels():
    page = load_page()
    for token in ('GLOBAL E-STOP', 'Görev Atama', 'CBAA', 'Ajan Kartları', 'Topic Haritası',
                  '/api/state', '/api/submit_task', '/api/override', 'motor_runtime',
                  'Şarj İstasyonuna Dön', '/api/go_charge', 'ŞARJ'):
        assert token in page


def test_charger_station_preset():
    assert CHARGER == (0.0, 0.0, 0.0)
    assert STATIONS['Şarj İstasyonu'] == CHARGER
