#include "MeshTypes.h"
#include "TestUtil.h"
#include "mesh/generated/meshtastic/config.pb.h"
#include "gps/RTC.h"
#include "modules/lorabeacon/lb_codec.h"
#include "modules/lorabeacon/lb_core.h"

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include <sys/time.h>
#include <time.h>
#include <unity.h>
#include <vector>

namespace
{

struct JsonVector {
    std::string nombre;
    std::string hex;
    size_t declared_bytes = 0;
};

int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return 10 + (c - 'a');
    }
    if (c >= 'A' && c <= 'F') {
        return 10 + (c - 'A');
    }
    return -1;
}

std::vector<uint8_t> hex_to_bytes(const std::string &hex)
{
    TEST_ASSERT_EQUAL_UINT_MESSAGE(0, hex.size() % 2, "Hex string length must be even");
    std::vector<uint8_t> out;
    out.reserve(hex.size() / 2);
    for (size_t i = 0; i < hex.size(); i += 2) {
        int hi = hex_nibble(hex[i]);
        int lo = hex_nibble(hex[i + 1]);
        TEST_ASSERT_TRUE_MESSAGE(hi >= 0 && lo >= 0, "Invalid hex digit");
        out.push_back(static_cast<uint8_t>((hi << 4) | lo));
    }
    return out;
}

std::map<std::string, JsonVector> load_vectors()
{
    std::ifstream in("src/modules/lorabeacon/proto/formato1.json");
    TEST_ASSERT_TRUE_MESSAGE(in.is_open(), "Cannot open src/modules/lorabeacon/proto/formato1.json");
    std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());

    size_t pos = content.find("\"vectores\"");
    TEST_ASSERT_TRUE_MESSAGE(pos != std::string::npos, "Missing 'vectores' key in formato1.json");

    std::map<std::string, JsonVector> result;
    const std::string kNombreKey = "\"nombre\": \"";
    const std::string kHexKey = "\"hex\": \"";
    const std::string kBytesKey = "\"bytes\": ";

    while (true) {
        size_t n_start = content.find(kNombreKey, pos);
        if (n_start == std::string::npos) {
            break;
        }
        n_start += kNombreKey.size();
        size_t n_end = content.find('"', n_start);
        TEST_ASSERT_TRUE(n_end != std::string::npos);

        size_t h_start = content.find(kHexKey, n_end);
        TEST_ASSERT_TRUE(h_start != std::string::npos);
        h_start += kHexKey.size();
        size_t h_end = content.find('"', h_start);
        TEST_ASSERT_TRUE(h_end != std::string::npos);

        size_t b_start = content.find(kBytesKey, h_end);
        TEST_ASSERT_TRUE(b_start != std::string::npos);
        b_start += kBytesKey.size();
        char *b_end = nullptr;
        unsigned long declared = std::strtoul(content.c_str() + b_start, &b_end, 10);
        TEST_ASSERT_TRUE(b_end != content.c_str() + b_start);

        JsonVector vec;
        vec.nombre = content.substr(n_start, n_end - n_start);
        vec.hex = content.substr(h_start, h_end - h_start);
        vec.declared_bytes = static_cast<size_t>(declared);

        TEST_ASSERT_EQUAL_UINT(vec.declared_bytes * 2, vec.hex.size());
        TEST_ASSERT_EQUAL_MESSAGE(0, result.count(vec.nombre), "Duplicate vector name");
        result[vec.nombre] = vec;
        pos = static_cast<size_t>(b_end - content.c_str());
    }

    TEST_ASSERT_EQUAL_UINT_MESSAGE(25, result.size(), "Expected exactly 25 vectors in formato1.json");
    return result;
}

lorabeacon_Paquete as_formato(lorabeacon_Paquete pkt, uint32_t formato)
{
    pkt.formato = formato;
    return pkt;
}

lorabeacon_Paquete as_formato1(lorabeacon_Paquete pkt)
{
    return as_formato(pkt, 1);
}

lorabeacon_Paquete decode_vector(const std::map<std::string, JsonVector> &vecs, const char *nombre)
{
    auto raw = hex_to_bytes(vecs.at(nombre).hex);
    lorabeacon_Paquete dec = lorabeacon_Paquete_init_zero;
    TEST_ASSERT_TRUE_MESSAGE(lb_decode_paquete(raw.data(), raw.size(), &dec), nombre);
    return dec;
}

void assert_encode_matches_vector(const std::map<std::string, JsonVector> &vecs, const char *nombre,
                                  const lorabeacon_Paquete &pkt, lorabeacon_Paquete *out_decoded = nullptr)
{
    auto it = vecs.find(nombre);
    TEST_ASSERT_TRUE_MESSAGE(it != vecs.end(), nombre);
    std::vector<uint8_t> expected = hex_to_bytes(it->second.hex);

    uint8_t buf[128];
    size_t len = 0;
    TEST_ASSERT_TRUE_MESSAGE(lb_encode_paquete(&pkt, buf, sizeof(buf), &len), nombre);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(expected.size(), len, nombre);
    if (!expected.empty()) {
        TEST_ASSERT_EQUAL_UINT8_ARRAY_MESSAGE(expected.data(), buf, expected.size(), nombre);
    }

    lorabeacon_Paquete decoded = lorabeacon_Paquete_init_zero;
    TEST_ASSERT_TRUE_MESSAGE(lb_decode_paquete(expected.data(), expected.size(), &decoded), nombre);
    TEST_ASSERT_EQUAL_UINT32(pkt.formato, decoded.formato);
    TEST_ASSERT_EQUAL_UINT32(pkt.ts_tx, decoded.ts_tx);
    TEST_ASSERT_EQUAL_UINT16(pkt.which_cuerpo, decoded.which_cuerpo);
    if (out_decoded) {
        *out_decoded = decoded;
    }
}

constexpr uint32_t kT0 = 1797357600UL;
constexpr uint32_t kIdA = 0xA1B2C3D4UL;
constexpr uint32_t kIdB = 0x5E6F7081UL;
constexpr uint32_t kIdX = 0x0BADF00DUL;

constexpr lorabeacon_Posicion kPos1 = {-330472001, -716127003, 412, kT0 - 20};
constexpr lorabeacon_Posicion kPos2 = {-330475120, -716131458, 405, kT0 + 90};

} // namespace

void test_lb_constants()
{
    TEST_ASSERT_EQUAL_INT(300, LB_PORTNUM);
    TEST_ASSERT_EQUAL_INT(22, LB_MAX_TX_POWER_DBM);
    TEST_ASSERT_EQUAL_INT(3, LB_PROTO_FORMATO);
    TEST_ASSERT_EQUAL_INT(60000, LB_T_LATIDO_MS);
    TEST_ASSERT_EQUAL_INT(5000, LB_BOOT_LATIDO_DELAY_MS);
    TEST_ASSERT_EQUAL_INT(195000, LB_GW_FAILOVER_TIMEOUT_MS);
    TEST_ASSERT_EQUAL_INT(32, LB_PKI_PUBKEY_LEN);
}

void test_lb_clamp_tx_power()
{
    TEST_ASSERT_EQUAL_INT(0, lb_clamp_tx_power(-5));
    TEST_ASSERT_EQUAL_INT(0, lb_clamp_tx_power(0));
    TEST_ASSERT_EQUAL_INT(15, lb_clamp_tx_power(15));
    TEST_ASSERT_EQUAL_INT(22, lb_clamp_tx_power(22));
    TEST_ASSERT_EQUAL_INT(22, lb_clamp_tx_power(30));
}

void test_lb_vectores_formato1_validos()
{
    auto vecs = load_vectors();
    lorabeacon_Paquete dec = lorabeacon_Paquete_init_zero;

    assert_encode_matches_vector(vecs, "mayday_primer_envio",
                                 as_formato1(lb_build_mayday(kT0, kIdA, 0, true, &kPos1)), &dec);
    TEST_ASSERT_TRUE(dec.cuerpo.mayday.has_ultima_pos);
    TEST_ASSERT_EQUAL_UINT32(kIdA, dec.cuerpo.mayday.mayday_id);
    TEST_ASSERT_EQUAL_INT32(-330472001, dec.cuerpo.mayday.ultima_pos.lat_i);

    assert_encode_matches_vector(
        vecs, "latido_en_mayday",
        as_formato1(lb_build_latido(kT0 + 30, lorabeacon_Modo_WEARABLE, lorabeacon_EstadoLocal_INMOVIL, 42, true, kIdA)), &dec);
    TEST_ASSERT_EQUAL_UINT32(kIdA, dec.cuerpo.latido.mayday_activo);

    assert_encode_matches_vector(vecs, "mayday_copia", as_formato1(lb_build_mayday(kT0 + 60, kIdA, 1, true, &kPos1)));
    assert_encode_matches_vector(vecs, "cancelacion", as_formato1(lb_build_cancelacion(kT0 + 95, kIdA, 0, true, &kPos2)));
    assert_encode_matches_vector(vecs, "cancelacion_copia", as_formato1(lb_build_cancelacion(kT0 + 155, kIdA, 1, true, &kPos2)));
    assert_encode_matches_vector(vecs, "mayday_nuevo_tras_cancelar", as_formato1(lb_build_mayday(kT0 + 400, kIdB, 0, true, &kPos2)));
    assert_encode_matches_vector(vecs, "cancelacion_sin_mayday", as_formato1(lb_build_cancelacion(kT0 + 500, kIdX, 0, true, &kPos1)));

    assert_encode_matches_vector(vecs, "mayday_sin_fix_sin_hora",
                                 as_formato1(lb_build_mayday(0, 0x13572468UL, 0, false, nullptr)), &dec);
    TEST_ASSERT_FALSE(dec.cuerpo.mayday.has_ultima_pos);

    assert_encode_matches_vector(
        vecs, "latido_normal",
        as_formato1(lb_build_latido(kT0, lorabeacon_Modo_WEARABLE, lorabeacon_EstadoLocal_EN_MOVIMIENTO, 41, true, 0)));

    assert_encode_matches_vector(
        vecs, "latido_quieto_sin_clave",
        as_formato1(lb_build_latido(kT0, lorabeacon_Modo_WEARABLE, lorabeacon_EstadoLocal_QUIETO, 7, false, 0)), &dec);
    TEST_ASSERT_FALSE(dec.cuerpo.latido.clave_gateway);

    assert_encode_matches_vector(
        vecs, "latido_tras_reinicio",
        as_formato1(lb_build_latido(0, lorabeacon_Modo_WEARABLE, lorabeacon_EstadoLocal_ESTADO_SIN_DATO, 0, true, 0)), &dec);
    TEST_ASSERT_EQUAL_UINT32(0, dec.cuerpo.latido.contador);

    assert_encode_matches_vector(
        vecs, "latido_repetidor",
        as_formato1(lb_build_latido(kT0, lorabeacon_Modo_REPETIDOR, lorabeacon_EstadoLocal_ESTADO_SIN_DATO, 300, false, 0)), &dec);
    TEST_ASSERT_FALSE(dec.cuerpo.latido.has_bat_pct);
    TEST_ASSERT_EQUAL_UINT32(300, dec.cuerpo.latido.contador);

    assert_encode_matches_vector(
        vecs, "latido_gateway",
        as_formato1(lb_build_latido(kT0, lorabeacon_Modo_GATEWAY, lorabeacon_EstadoLocal_ESTADO_SIN_DATO, 12, false, 0)));

    assert_encode_matches_vector(
        vecs, "latido_con_numero_servicio",
        as_formato1(lb_build_latido(kT0 + 60, lorabeacon_Modo_WEARABLE, lorabeacon_EstadoLocal_EN_MOVIMIENTO, 43, true, 0, 319)),
        &dec);
    TEST_ASSERT_EQUAL_UINT32(319, dec.cuerpo.latido.numero_servicio);

    assert_encode_matches_vector(vecs, "inmovilidad", as_formato1(lb_build_inmovilidad(kT0 + 150, 150, kT0)), &dec);
    TEST_ASSERT_EQUAL_UINT32(150, dec.cuerpo.inmovilidad.seg_quieto);
    TEST_ASSERT_EQUAL_UINT32(kT0, dec.cuerpo.inmovilidad.ts_inicio);

    assert_encode_matches_vector(vecs, "inmovilidad_sin_hora", as_formato1(lb_build_inmovilidad(0, 210, 0)), &dec);
    TEST_ASSERT_EQUAL_UINT32(210, dec.cuerpo.inmovilidad.seg_quieto);
    TEST_ASSERT_EQUAL_UINT32(0, dec.cuerpo.inmovilidad.ts_inicio);

    // Formato 2 (D99): bateria en Latido + alimentacion externa + Confirmacion mayday
    assert_encode_matches_vector(
        vecs, "latido_con_bateria",
        as_formato(lb_build_latido(kT0 + 120, lorabeacon_Modo_WEARABLE, lorabeacon_EstadoLocal_EN_MOVIMIENTO, 45, true, 0, 319, true, 84), 2),
        &dec);
    TEST_ASSERT_TRUE(dec.cuerpo.latido.has_bat_pct);
    TEST_ASSERT_EQUAL_UINT32(84, dec.cuerpo.latido.bat_pct);

    assert_encode_matches_vector(
        vecs, "latido_alimentacion_externa",
        as_formato(lb_build_latido(kT0 + 120, lorabeacon_Modo_REPETIDOR, lorabeacon_EstadoLocal_ESTADO_SIN_DATO, 301, false, 0, 0, true, 101), 2),
        &dec);
    TEST_ASSERT_TRUE(dec.cuerpo.latido.has_bat_pct);
    TEST_ASSERT_EQUAL_UINT32(101, dec.cuerpo.latido.bat_pct);

    assert_encode_matches_vector(vecs, "confirmacion_mayday", as_formato(lb_build_confirmacion(kT0 + 5, kIdA), 2), &dec);
    TEST_ASSERT_EQUAL_UINT16(lorabeacon_Paquete_confirmacion_tag, dec.which_cuerpo);
    TEST_ASSERT_EQUAL_UINT32(kIdA, dec.cuerpo.confirmacion.mayday_id);

    // Formato 3 nativo (D125, D126): aviso de apagado por calor, sin campos
    assert_encode_matches_vector(vecs, "apagado_termico", lb_build_apagado_termico(kT0 + 200), &dec);
    TEST_ASSERT_EQUAL_UINT16(lorabeacon_Paquete_apagado_termico_tag, dec.which_cuerpo);
    TEST_ASSERT_TRUE(lb_validate_paquete(dec));
}

void test_lb_vectores_robustez_y_futuro()
{
    auto vecs = load_vectors();

    {
        auto raw = hex_to_bytes(vecs.at("formato_futuro").hex);
        lorabeacon_Paquete dec = lorabeacon_Paquete_init_zero;
        TEST_ASSERT_TRUE(lb_decode_paquete(raw.data(), raw.size(), &dec));
        TEST_ASSERT_EQUAL_UINT32(4, dec.formato);
        TEST_ASSERT_EQUAL_UINT32(kT0, dec.ts_tx);
        TEST_ASSERT_EQUAL_UINT16(lorabeacon_Paquete_mayday_tag, dec.which_cuerpo);
        TEST_ASSERT_EQUAL_UINT32(kIdA, dec.cuerpo.mayday.mayday_id);
        TEST_ASSERT_TRUE(dec.cuerpo.mayday.has_ultima_pos);
        TEST_ASSERT_EQUAL_INT32(-330472001, dec.cuerpo.mayday.ultima_pos.lat_i);
        TEST_ASSERT_EQUAL_INT32(-716127003, dec.cuerpo.mayday.ultima_pos.lon_i);
        TEST_ASSERT_EQUAL_INT32(412, dec.cuerpo.mayday.ultima_pos.alt_m);
        TEST_ASSERT_EQUAL_UINT32(1797357580UL, dec.cuerpo.mayday.ultima_pos.ts_fix);
    }

    {
        auto raw = hex_to_bytes(vecs.at("robustez_truncado").hex);
        lorabeacon_Paquete dec = lorabeacon_Paquete_init_zero;
        TEST_ASSERT_FALSE(lb_decode_paquete(raw.data(), raw.size(), &dec));
    }

    {
        auto raw = hex_to_bytes(vecs.at("robustez_vacio").hex);
        TEST_ASSERT_EQUAL_UINT(0, raw.size());
        lorabeacon_Paquete dec = lorabeacon_Paquete_init_zero;
        TEST_ASSERT_TRUE(lb_decode_paquete(raw.data(), raw.size(), &dec));
        TEST_ASSERT_EQUAL_UINT32(0, dec.formato);
        TEST_ASSERT_EQUAL_UINT32(0, dec.ts_tx);
        TEST_ASSERT_EQUAL_UINT16(0, dec.which_cuerpo);
        TEST_ASSERT_FALSE(lb_validate_paquete(dec));
    }

    // D125: un latido antiguo con temp_dc (campo 6 reservado) se acepta y la temperatura se ignora
    {
        lorabeacon_Paquete dec = decode_vector(vecs, "legado_latido_con_temperatura");
        TEST_ASSERT_EQUAL_UINT32(2, dec.formato);
        TEST_ASSERT_EQUAL_UINT16(lorabeacon_Paquete_latido_tag, dec.which_cuerpo);
        TEST_ASSERT_EQUAL_UINT32(45, dec.cuerpo.latido.contador);
        TEST_ASSERT_EQUAL_UINT32(319, dec.cuerpo.latido.numero_servicio);
        TEST_ASSERT_TRUE(dec.cuerpo.latido.has_bat_pct);
        TEST_ASSERT_EQUAL_UINT32(84, dec.cuerpo.latido.bat_pct);
        TEST_ASSERT_TRUE(lb_validate_paquete(dec));
    }
    // D125: una Termica antigua (campo 7 reservado) queda sin cuerpo y no es valida
    {
        lorabeacon_Paquete dec = decode_vector(vecs, "legado_termica");
        TEST_ASSERT_EQUAL_UINT32(1, dec.formato);
        TEST_ASSERT_EQUAL_UINT16(0, dec.which_cuerpo);
        TEST_ASSERT_FALSE(lb_validate_paquete(dec));
    }

    // D100 / A6-03: mayday/cancelacion/confirmacion con id 0 se rechazan en lb_validate_paquete
    TEST_ASSERT_FALSE(lb_validate_paquete(lb_build_mayday(kT0, 0, 0, false, nullptr)));
    TEST_ASSERT_FALSE(lb_validate_paquete(lb_build_cancelacion(kT0, 0, 0, false, nullptr)));
    TEST_ASSERT_FALSE(lb_validate_paquete(lb_build_confirmacion(kT0, 0)));
    TEST_ASSERT_TRUE(lb_validate_paquete(lb_build_confirmacion(kT0, kIdA)));
}

void test_lb_temp_conversions()
{
    int32_t dc = 0;
    TEST_ASSERT_TRUE(lb_celsius_to_dc(36.4f, &dc));
    TEST_ASSERT_EQUAL_INT32(364, dc);
    TEST_ASSERT_TRUE(lb_celsius_to_dc(0.0f, &dc));
    TEST_ASSERT_EQUAL_INT32(0, dc);
    TEST_ASSERT_TRUE(lb_celsius_to_dc(-2.5f, &dc));
    TEST_ASSERT_EQUAL_INT32(-25, dc);
    TEST_ASSERT_TRUE(lb_celsius_to_dc(61.2f, &dc));
    TEST_ASSERT_EQUAL_INT32(612, dc);

    TEST_ASSERT_FALSE(lb_celsius_to_dc(NAN, &dc));
    TEST_ASSERT_FALSE(lb_celsius_to_dc(-100.0f, &dc));
    TEST_ASSERT_FALSE(lb_celsius_to_dc(200.0f, &dc));
    TEST_ASSERT_FALSE(lb_celsius_to_dc(25.0f, nullptr));

    TEST_ASSERT_EQUAL_INT32(0, lb_nrf_temp_q4_to_dc(0));
    TEST_ASSERT_EQUAL_INT32(250, lb_nrf_temp_q4_to_dc(100));
    TEST_ASSERT_EQUAL_INT32(365, lb_nrf_temp_q4_to_dc(146));
    TEST_ASSERT_EQUAL_INT32(-25, lb_nrf_temp_q4_to_dc(-10));
    TEST_ASSERT_EQUAL_INT32(613, lb_nrf_temp_q4_to_dc(245));
}

void test_lb_gateway_tracker_and_pubkey()
{
    LbGatewayTracker tracker;
    TEST_ASSERT_EQUAL_UINT32(0, tracker.gateway_node_num);

    lorabeacon_Paquete wearable_latido =
        lb_build_latido(kT0, lorabeacon_Modo_WEARABLE, lorabeacon_EstadoLocal_ESTADO_SIN_DATO, 0, false, 0);
    lorabeacon_Paquete repetidor_latido =
        lb_build_latido(kT0, lorabeacon_Modo_REPETIDOR, lorabeacon_EstadoLocal_ESTADO_SIN_DATO, 1, false, 0);
    lorabeacon_Paquete gateway_latido =
        lb_build_latido(kT0, lorabeacon_Modo_GATEWAY, lorabeacon_EstadoLocal_ESTADO_SIN_DATO, 2, false, 0);

    TEST_ASSERT_FALSE(tracker.observe_paquete(0x11111111UL, wearable_latido));
    TEST_ASSERT_FALSE(tracker.observe_paquete(0x22222222UL, repetidor_latido));
    TEST_ASSERT_EQUAL_UINT32(0, tracker.gateway_node_num);

    TEST_ASSERT_FALSE(tracker.observe_paquete(0, gateway_latido, 1000, true));
    TEST_ASSERT_TRUE(tracker.observe_paquete(0xAABBCCDDUL, gateway_latido, 1000, true));
    TEST_ASSERT_EQUAL_UINT32(0xAABBCCDDUL, tracker.gateway_node_num);
    TEST_ASSERT_FALSE(tracker.observe_paquete(0xAABBCCDDUL, gateway_latido, 2000, true));

    // D100: Anti-spoofing y failover tras > 3 latidos sin respuesta del gateway actual
    TEST_ASSERT_FALSE(tracker.observe_paquete(0xDEADBEEFUL, gateway_latido, 10000, true)); // muy pronto
    TEST_ASSERT_FALSE(tracker.observe_paquete(0xDEADBEEFUL, gateway_latido, 250000, false)); // sin pubkey
    TEST_ASSERT_TRUE(tracker.observe_paquete(0xDEADBEEFUL, gateway_latido, 250000, true)); // timeout + pubkey
    TEST_ASSERT_EQUAL_UINT32(0xDEADBEEFUL, tracker.gateway_node_num);

    uint8_t zero_key[LB_PKI_PUBKEY_LEN] = {};
    uint8_t valid_key[LB_PKI_PUBKEY_LEN] = {};
    valid_key[0] = 0x42;

    TEST_ASSERT_FALSE(lb_has_valid_public_key(nullptr, LB_PKI_PUBKEY_LEN));
    TEST_ASSERT_FALSE(lb_has_valid_public_key(valid_key, 16));
    TEST_ASSERT_FALSE(lb_has_valid_public_key(zero_key, LB_PKI_PUBKEY_LEN));
    TEST_ASSERT_TRUE(lb_has_valid_public_key(valid_key, LB_PKI_PUBKEY_LEN));
}

void test_lb_d123_modo_por_rol_y_latido_periodico()
{
    TEST_ASSERT_EQUAL_INT(lorabeacon_Modo_WEARABLE, lb_modo_por_rol(meshtastic_Config_DeviceConfig_Role_CLIENT_MUTE));
    TEST_ASSERT_EQUAL_INT(lorabeacon_Modo_REPETIDOR, lb_modo_por_rol(meshtastic_Config_DeviceConfig_Role_ROUTER));
    TEST_ASSERT_EQUAL_INT(lorabeacon_Modo_REPETIDOR, lb_modo_por_rol(meshtastic_Config_DeviceConfig_Role_REPEATER));
    TEST_ASSERT_EQUAL_INT(lorabeacon_Modo_REPETIDOR, lb_modo_por_rol(meshtastic_Config_DeviceConfig_Role_ROUTER_LATE));
    TEST_ASSERT_EQUAL_INT(lorabeacon_Modo_GATEWAY, lb_modo_por_rol(meshtastic_Config_DeviceConfig_Role_CLIENT));
    TEST_ASSERT_EQUAL_INT(lorabeacon_Modo_MODO_DESCONOCIDO, lb_modo_por_rol(meshtastic_Config_DeviceConfig_Role_TRACKER));

    TEST_ASSERT_TRUE(lb_latido_periodico(lorabeacon_Modo_WEARABLE));
    TEST_ASSERT_TRUE(lb_latido_periodico(lorabeacon_Modo_REPETIDOR));
    TEST_ASSERT_FALSE(lb_latido_periodico(lorabeacon_Modo_GATEWAY));
}

void test_lb_d118_escalones_termicos()
{
    // Escalon 1: hace falta sostener >= 55,0 C durante 30 s; vuelve a 0 bajo 50,0 C (histeresis)
    LbTermico t;
    TEST_ASSERT_EQUAL_UINT8(0, t.observar(549, 0, false));
    TEST_ASSERT_EQUAL_UINT8(0, t.observar(560, 1000, false));
    TEST_ASSERT_EQUAL_UINT8(0, t.observar(560, 30999, false));
    TEST_ASSERT_EQUAL_UINT8(1, t.observar(560, 31000, false));
    TEST_ASSERT_EQUAL_UINT8(1, t.observar(520, 40000, false)); // entre 50 y 55: sigue en 1
    TEST_ASSERT_EQUAL_UINT8(0, t.observar(499, 45000, false));

    // Una baja momentanea reinicia la cuenta del sostenido
    LbTermico r;
    r.observar(560, 0, false);
    r.observar(540, 20000, false);
    TEST_ASSERT_EQUAL_UINT8(0, r.observar(560, 35000, false));
    TEST_ASSERT_EQUAL_UINT8(1, r.observar(560, 65000, false));

    // Escalon 2: >= 62,0 C sostenidos 15 s; es terminal
    LbTermico a;
    TEST_ASSERT_EQUAL_UINT8(0, a.observar(630, 0, false));
    TEST_ASSERT_EQUAL_UINT8(0, a.observar(630, 14999, false));
    TEST_ASSERT_EQUAL_UINT8(2, a.observar(630, 15000, false));
    TEST_ASSERT_EQUAL_UINT8(2, a.observar(300, 20000, false));

    // Con mayday activo no se apaga: queda en escalon 1 (D129)
    LbTermico m;
    m.observar(630, 0, true);
    TEST_ASSERT_EQUAL_UINT8(1, m.observar(630, 15000, true));
    TEST_ASSERT_EQUAL_UINT8(1, m.observar(650, 60000, true));
    TEST_ASSERT_EQUAL_UINT8(2, m.observar(650, 61000, false)); // el mayday se cancelo y sigue caliente
}

void test_lb_rtc_b08_valid_time()
{
    resetRTCStateForTests();
    TEST_ASSERT_EQUAL_UINT32(0, getValidTime(RTCQualityFromNet));

    const time_t epoch = time(NULL) + SEC_PER_DAY;
    struct timeval tv = {epoch, 0};

    TEST_ASSERT_EQUAL_INT(RTCSetResultSuccess, perhapsSetRTC(RTCQualityDevice, &tv));
    TEST_ASSERT_EQUAL_UINT32(0, getValidTime(RTCQualityFromNet));

    TEST_ASSERT_EQUAL_INT(RTCSetResultSuccess, perhapsSetRTC(RTCQualityFromNet, &tv));
    TEST_ASSERT_UINT32_WITHIN(2, static_cast<uint32_t>(epoch), getValidTime(RTCQualityFromNet));

    TEST_ASSERT_EQUAL_INT(RTCSetResultSuccess, perhapsSetRTC(RTCQualityGPS, &tv));
    TEST_ASSERT_UINT32_WITHIN(2, static_cast<uint32_t>(epoch), getValidTime(RTCQualityFromNet));

    resetRTCStateForTests();
}

void setUp(void) {}
void tearDown(void) {}

void setup()
{
    initializeTestEnvironment();
    UNITY_BEGIN();
    RUN_TEST(test_lb_constants);
    RUN_TEST(test_lb_clamp_tx_power);
    RUN_TEST(test_lb_vectores_formato1_validos);
    RUN_TEST(test_lb_vectores_robustez_y_futuro);
    RUN_TEST(test_lb_temp_conversions);
    RUN_TEST(test_lb_gateway_tracker_and_pubkey);
    RUN_TEST(test_lb_d123_modo_por_rol_y_latido_periodico);
    RUN_TEST(test_lb_d118_escalones_termicos);
    RUN_TEST(test_lb_rtc_b08_valid_time);
    exit(UNITY_END());
}

void loop() {}
