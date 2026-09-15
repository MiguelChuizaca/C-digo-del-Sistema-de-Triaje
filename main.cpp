#include <Arduino.h>
#include "esp32-hal-cpu.h"
#include <esp_timer.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <HX711.h>
#include <Adafruit_MLX90614.h>
#include <math.h>

#include <MAX30105.h>
#include <spo2_algorithm.h>
#include <heartRate.h>

#include <Preferences.h>

#include <HTTPClient.h>
#include <WiFiClientSecure.h>

// =====================================================
// REVISION 2026-09-13:
// - BPM mas robusto contra picos espurios y doble conteo: RR por mediana/MAD,
//   mayor persistencia y consenso entre estimadores independientes.
// - El BPM final del MAX30102 se obtiene por consenso interno en lugar de dejar
//   que un unico detector domine el resultado.
// - La presion usa exactamente el mismo BPM final que se publica en la interfaz.
// - La grafica conserva la misma interfaz, pero al finalizar limita la
//   representacion visual a ~20 ciclos para que las ondas sean mas legibles.
// Los umbrales clinicos del triaje no se modifican.
// =====================================================

// =====================================================
// REVISION 2026-09-14 - VALIDACION CON 13 COMPARACIONES:
// - La salida BPM solo se publica cuando existe evidencia interna suficiente.
// - Si MAX30102 y lobulo discrepan, se evita forzar/promediar un valor dudoso.
// - Los BPM congelados de cada sensor se mantienen inmutables para diagnostico.
// - La presion se calcula solo con el BPM unificado validado.
// - Correccion provisional +6 mmHg en diastolica por sesgo observado en la
//   tabla de 13 comparaciones; debe revalidarse con un conjunto independiente.
// =====================================================

// =====================================================
// REVISION 2026-09-14 - MODO TERMICO / BAJA CARGA:
// - CPU limitada a 160 MHz para reducir consumo y temperatura del ESP32.
// - WiFi con ahorro de energia y potencia TX moderada (13 dBm).
// - MAX30102 limitado a un brillo LED maximo de 180/255.
// - LEDs del MAX30102 se apagan automaticamente al terminar su medicion
//   y mientras el sistema espera al siguiente paciente.
// - Diagnostico cardiovascular web actualizado a 700 ms para reducir
//   trafico WiFi y carga de construccion/transmision de JSON.
// =====================================================

// =====================================================
// REVISION 2026-09-15 - CONFIRMACION ESPECIAL SOLO PARA BPM > 120:
// - Los BPM de hasta 120 se procesan y publican con la logica normal existente.
// - Un candidato MAYOR a 120 BPM solo puede publicarse si se confirma mediante
//   al menos 10 picos consecutivos compatibles con ese ritmo alto.
// - Si aparecen 1-9 picos altos aislados, se descartan como posible artefacto.
// - Al finalizar la ventana SIEMPRE se intenta publicar el mejor BPM numerico
//   realmente medido. Si un candidato >120 no reune 10 picos consecutivos,
//   se descarta como taquicardia y puede corregirse como armonico 2x de respaldo.
// =====================================================

// =====================================================
//  SISTEMA MULTINIVEL DE TRIAJE AUTOMATIZADO - ESP32
//  REVISION COMPLETA: interfaces originales de diagnóstico incluidas
//  INTEGRACION CODIGO 2: temporizacion de picos en microsegundos,
//  mayor sensibilidad para senal debil del lobulo y motivo detallado de triaje.
// =====================================================
// Secuencia completa:
// 1) HX711 + HC-SR04: peso y estatura durante 15 segundos.
// 2) Pausa guiada entre sensores para que el paciente cambie de posicion.
// 3) MLX90614: temperatura corporal durante 20 segundos.
// 4) Pausa guiada antes de las senales cardiovasculares.
// 5) MAX30102 + sensor de pulso en lobulo: BPM y SpO2 durante 20 segundos.
// 6) Estimacion experimental de presion arterial y resultados finales.
//
// IMPORTANTE:
// - La presion arterial calculada por PTT aproximado es experimental.
// - El sistema es un prototipo de apoyo al triaje y no reemplaza equipos medicos.
// - Todos los sensores tienen pines de senal independientes.

// =====================================================
//  REVISION: SELECCION FINAL DE BPM POR MAYOR FIABILIDAD
// =====================================================
// Se conserva la secuencia original: primero se mide el MAX30102 y luego
// el sensor analogico del lobulo. Cada lectura se congela junto con un
// indice de fiabilidad calculado a partir de estabilidad, cantidad de
// muestras, calidad de senal y concordancia entre estimadores internos.
// Al finalizar ambos sensores no se promedian sus BPM: se publica solamente
// la lectura del sensor que obtuvo la mayor fiabilidad. En empate se conserva
// la lectura del lobulo, manteniendo el comportamiento visual previo.

// =====================================================
//  REVISION: EDAD OBLIGATORIA + TRIAJE AJUSTADO POR EDAD
// =====================================================
// Se conservan todas las lineas y funciones anteriores. Se agregan:
// - registro obligatorio de la edad antes de permitir que la balanza inicie;
// - perfiles de frecuencia cardiaca en reposo dependientes de la edad;
// - perfil 15-60 ajustado a prioritario desde 110 BPM y urgente por encima de 120 BPM; 61-64 conserva el rango anterior;
// - limite inferior de 50 BPM para pacientes de 65 años o mas;
// - IMC exclusivamente informativo, sin participacion en el nivel de triaje;
// - presion experimental solo informativa en menores de 15 años, porque su
//   evaluacion pediatrica real necesita edad, sexo y percentil de estatura.
// Los umbrales siguen siendo configurables y requieren validacion clinica.

// =====================================================
//                         PINES
// =====================================================
// HX711
#define HX711_DT       19
#define HX711_SCK      18

// HC-SR04
#define TRIG_PIN       25
#define ECHO_PIN       34

// MLX90614 - primer bus I2C
#define MLX_SDA_PIN    21
#define MLX_SCL_PIN    22

// MAX30102 - segundo bus I2C independiente
#define MAX_SDA_PIN    32
#define MAX_SCL_PIN    33

// Sensor de pulso analogico en lobulo de oreja
#define PULSE_PIN      35

#define INVERT_MAX_SIGNAL   0
#define INVERT_PULSE_SIGNAL 0

// =====================================================
//       RANGO AMPLIADO PARA DETECCION DE ANOMALIAS
// =====================================================
// Estos limites son de validacion tecnica del prototipo, no rangos de
// normalidad clinica. Permiten conservar bradicardias y taquicardias
// marcadas para que el triaje pueda identificarlas en lugar de descartarlas.
// Con Fs = 100 Hz, el sistema admite aproximadamente de 20 a 250 BPM.
const float BPM_SENSOR_MIN = 20.0f;
const float BPM_SENSOR_MAX = 250.0f;
const unsigned long IBI_SENSOR_MIN_MS = 240UL;   // 250 BPM
const unsigned long IBI_SENSOR_MAX_MS = 3000UL;  // 20 BPM

// Criterios de PUBLICACION, no limites fisiologicos. Un BPM extremo se conserva
// si varios estimadores independientes lo sostienen; si no, se pide repetir.
const float BPM_FIABILIDAD_MIN_SENSOR = 62.0f;
const float BPM_FIABILIDAD_MIN_SENSOR_UNICO = 70.0f;
const float BPM_FIABILIDAD_ALTA = 78.0f;
const float BPM_MARGEN_FIABILIDAD_SELECCION = 18.0f;
const float BPM_CONCORDANCIA_ABS = 10.0f;
const float BPM_CONCORDANCIA_REL = 0.10f;
const float BPM_IBI_CV_MAX = 0.12f;

// =====================================================
//                    BUSES I2C SEPARADOS
// =====================================================
// Wire se usa exclusivamente para MLX90614.
// I2C_MAX se usa exclusivamente para MAX30102.
TwoWire I2C_MAX = TwoWire(1);

// =====================================================
//                         WIFI AP
// =====================================================
const char* AP_SSID = "Sistema_Triaje_ESP32";
const char* AP_PASS = "12345678";

WebServer server(80);

IPAddress local_IP(192, 168, 4, 1);
IPAddress gateway(192, 168, 4, 1);
IPAddress subnet(255, 255, 255, 0);


// =====================================================
//       CONEXION A INTERNET Y SERVIDOR REMOTO
// =====================================================
// El punto de acceso local 192.168.4.1 se conserva. Adicionalmente, el
// ESP32 se conecta como cliente a un router con Internet mediante modo
// WIFI_AP_STA. Al finalizar cada medicion, publica el resultado en un
// servidor HTTPS para que el paciente lo consulte desde cualquier red.
//
// CAMBIE SOLAMENTE ESTOS CUATRO VALORES ANTES DE CARGAR EL PROGRAMA.
const char* WIFI_INTERNET_SSID = "Claro_CHUIZACA";
const char* WIFI_INTERNET_PASS = "0917450850";
const char* URL_SERVIDOR_RESULTADOS = "https://sistematriaje.com/api/guardar_resultado.php";
const char* CLAVE_API_SERVIDOR = "TriajeESP32_2026_JV_K8mP42xL";

// Credenciales editables desde la interfaz local. Los valores anteriores se
// conservan como respaldo para el primer arranque. Las nuevas credenciales se
// guardan en la memoria NVS del ESP32 y sobreviven reinicios o desconexiones.
Preferences preferenciasWiFiInternet;
String wifiInternetSSIDActual = String(WIFI_INTERNET_SSID);
String wifiInternetPASSActual = String(WIFI_INTERNET_PASS);

const char* NOMBRE_DISPOSITIVO_REMOTO = "ESP32-TRIAJE-01";
const bool SERVIDOR_REMOTO_HABILITADO = true;
const unsigned long INTERVALO_RECONEXION_WIFI_MS = 10000UL;
const unsigned long INTERVALO_REINTENTO_ENVIO_MS = 15000UL;
const unsigned long TIEMPO_MAXIMO_HTTP_MS = 7000UL;

bool resultadoRemotoEnviado = false;
bool resultadoRemotoPendiente = false;
bool envioRemotoEnCurso = false;
uint16_t intentosEnvioRemoto = 0;
unsigned long ultimoIntentoConexionInternet = 0;
unsigned long ultimoIntentoEnvioRemoto = 0;
String ultimoEstadoServidorRemoto = "Servidor remoto sin configurar";
String ultimaRespuestaServidorRemoto = "";
int ultimoCodigoHttpRemoto = 0;


// =====================================================
//       IDENTIFICACION PERSISTENTE DEL PACIENTE
// =====================================================
// Cada ciclo completo recibe un ID consecutivo de ocho digitos. El contador
// se conserva en la memoria NVS del ESP32, por lo que no vuelve a cero al
// reiniciar o desconectar la tarjeta. El ID se asigna cuando la balanza
// detecta a una persona y permanece congelado hasta pulsar "Nueva medicion".
Preferences preferenciasPacientes;
uint32_t contadorPacientesPersistente = 0;
String idPacienteActual = "--------";
bool idPacienteAsignado = false;


// =====================================================
//       EDAD DEL PACIENTE Y PERFIL DE TRIAJE
// =====================================================
// La edad se solicita en años completos antes de iniciar cada medicion.
// No se guarda de forma persistente: al pulsar "Nueva medicion" debe
// registrarse nuevamente para evitar asociar la edad de un paciente anterior.
int edadPaciente = 0;
bool edadPacienteConfirmada = false;

struct RangosFrecuenciaCardiacaEdad {
  float estableMin;
  float estableMax;
  float urgenteMin;
  float urgenteMax;
  const char* nombrePerfil;
};

enum NivelParametroPorEdad : uint8_t {
  PARAMETRO_EDAD_ESTABLE = 0,
  PARAMETRO_EDAD_PRIORITARIO = 1,
  PARAMETRO_EDAD_URGENTE = 2
};

RangosFrecuenciaCardiacaEdad obtenerRangosFrecuenciaCardiacaPorEdad(int edad) {
  // Rangos operativos de reposo para el prototipo. Los grupos pediatricos
  // se basan en referencias de frecuencia cardiaca por edad y se amplian
  // de forma conservadora segun la indicacion medica recibida para <=14 años.
  if (edad <= 2) {
    return RangosFrecuenciaCardiacaEdad{80.0f, 130.0f, 60.0f, 160.0f, "1 a 2 años"};
  }
  if (edad <= 5) {
    return RangosFrecuenciaCardiacaEdad{80.0f, 110.0f, 60.0f, 140.0f, "3 a 5 años"};
  }
  if (edad <= 11) {
    return RangosFrecuenciaCardiacaEdad{70.0f, 110.0f, 50.0f, 140.0f, "6 a 11 años"};
  }
  if (edad <= 14) {
    return RangosFrecuenciaCardiacaEdad{60.0f, 110.0f, 45.0f, 130.0f, "12 a 14 años"};
  }
  if (edad <= 60) {
    // Ajuste solicitado exclusivamente para 15 a 60 anos:
    // prioritario desde 110 BPM y urgente solamente cuando supera 120 BPM.
    // Los limites bajos anteriores se conservan.
    return RangosFrecuenciaCardiacaEdad{55.0f, 110.0f, 45.0f, 120.0f, "15 a 60 años"};
  }

  if (edad <= 64) {
    // Perfil anterior conservado sin cambios para 61 a 64 anos.
    return RangosFrecuenciaCardiacaEdad{55.0f, 105.0f, 45.0f, 120.0f, "61 a 64 años"};
  }

  // En pacientes de 65 años o mas, una FC menor de 50 BPM no se acepta
  // como estable dentro de la configuracion clinica solicitada.
  return RangosFrecuenciaCardiacaEdad{50.0f, 100.0f, 50.0f, 120.0f, "65 años o mas"};
}

NivelParametroPorEdad evaluarFrecuenciaCardiacaPorEdad(float bpm) {
  if (!edadPacienteConfirmada || bpm <= 0.0f || !isfinite(bpm)) {
    return PARAMETRO_EDAD_ESTABLE;
  }

  RangosFrecuenciaCardiacaEdad rangos = obtenerRangosFrecuenciaCardiacaPorEdad(edadPaciente);

  // Umbrales solicitados SOLO para 15 a 60 anos.
  // Limites bajos conservados: <45 urgente y 45-54 prioritario.
  if (edadPaciente >= 15 && edadPaciente <= 60) {
    if (bpm < 45.0f || bpm > 120.0f) {
      return PARAMETRO_EDAD_URGENTE;
    }
    if (bpm < 55.0f || bpm >= 110.0f) {
      return PARAMETRO_EDAD_PRIORITARIO;
    }
    return PARAMETRO_EDAD_ESTABLE;
  }

  if (bpm < rangos.urgenteMin || bpm > rangos.urgenteMax) {
    return PARAMETRO_EDAD_URGENTE;
  }
  if (bpm < rangos.estableMin || bpm > rangos.estableMax) {
    return PARAMETRO_EDAD_PRIORITARIO;
  }
  return PARAMETRO_EDAD_ESTABLE;
}

String obtenerPerfilEdadPaciente() {
  if (!edadPacienteConfirmada) return "Edad pendiente";
  RangosFrecuenciaCardiacaEdad rangos = obtenerRangosFrecuenciaCardiacaPorEdad(edadPaciente);
  return String(rangos.nombrePerfil);
}

bool presionParticipaEnTriajePorEdad() {
  // La presion calculada por PTT ya es experimental. En menores de 15 años
  // se muestra, pero no se usa para clasificar porque los limites pediatricos
  // reales dependen tambien del sexo y del percentil de estatura.
  return edadPacienteConfirmada && edadPaciente >= 15;
}

String obtenerResumenTriajePorEdad() {
  if (!edadPacienteConfirmada) {
    return "Ingrese la edad para habilitar la medicion.";
  }

  RangosFrecuenciaCardiacaEdad rangos = obtenerRangosFrecuenciaCardiacaPorEdad(edadPaciente);
  String resumen;
  if (edadPaciente >= 15 && edadPaciente <= 60) {
    resumen = "FC estable: 55-109 BPM | Prioritario: 110-120 BPM | Urgente: >120 BPM | IMC solo informativo";
  } else {
    resumen = "FC estable: ";
    resumen += String(rangos.estableMin, 0);
    resumen += "-";
    resumen += String(rangos.estableMax, 0);
    resumen += " BPM | IMC solo informativo";
  }

  if (!presionParticipaEnTriajePorEdad()) {
    resumen += " | Presion pediatrica solo informativa";
  }
  return resumen;
}

String construirMotivoFrecuenciaCardiacaPorEdad(float bpm) {
  if (!edadPacienteConfirmada || bpm <= 0.0f || !isfinite(bpm)) return "";

  RangosFrecuenciaCardiacaEdad rangos = obtenerRangosFrecuenciaCardiacaPorEdad(edadPaciente);
  NivelParametroPorEdad nivel = evaluarFrecuenciaCardiacaPorEdad(bpm);
  if (nivel == PARAMETRO_EDAD_ESTABLE) return "";

  // Mensaje exacto para el perfil 15 a 60 anos.
  if (edadPaciente >= 15 && edadPaciente <= 60) {
    String motivoEspecial;
    if (bpm > 120.0f || bpm < 45.0f) motivoEspecial = "URGENTE: ";
    else motivoEspecial = "PRIORITARIO: ";
    motivoEspecial += "frecuencia cardiaca ";
    motivoEspecial += (bpm < 55.0f) ? "baja (" : "elevada (";
    motivoEspecial += String(bpm, 0);
    motivoEspecial += " BPM; edad ";
    motivoEspecial += String(edadPaciente);
    motivoEspecial += " años, perfil 15 a 60 años";
    if (bpm >= 110.0f) {
      motivoEspecial += ", prioritario desde 110 BPM y urgente por encima de 120 BPM";
    } else {
      motivoEspecial += ", limites bajos conservados: prioritario 45-54 BPM y urgente menor a 45 BPM";
    }
    motivoEspecial += "). ";
    return motivoEspecial;
  }

  String motivo;
  if (nivel == PARAMETRO_EDAD_URGENTE) motivo = "URGENTE: ";
  else motivo = "PRIORITARIO: ";

  motivo += "frecuencia cardiaca ";
  motivo += (bpm < rangos.estableMin) ? "baja (" : "elevada (";
  motivo += String(bpm, 0);
  motivo += " BPM; edad ";
  motivo += String(edadPaciente);
  motivo += " años, perfil ";
  motivo += rangos.nombrePerfil;
  motivo += ", rango estable ";
  motivo += String(rangos.estableMin, 0);
  motivo += "-";
  motivo += String(rangos.estableMax, 0);
  motivo += " BPM";

  if (nivel == PARAMETRO_EDAD_URGENTE) {
    motivo += ", limite urgente menor a ";
    motivo += String(rangos.urgenteMin, 0);
    motivo += " o mayor a ";
    motivo += String(rangos.urgenteMax, 0);
    motivo += " BPM";
  }

  motivo += "). ";
  return motivo;
}

String formatearIdPaciente(uint32_t numero) {
  char bufferId[12];
  snprintf(bufferId, sizeof(bufferId), "%08lu", (unsigned long)numero);
  return String(bufferId);
}

void inicializarIdentificacionPacientes() {
  preferenciasPacientes.begin("triaje_ids", false);
  contadorPacientesPersistente = preferenciasPacientes.getUInt("contador", 0);
  idPacienteActual = "--------";
  idPacienteAsignado = false;

  Serial.print("Ultimo ID de paciente almacenado: ");
  Serial.println(formatearIdPaciente(contadorPacientesPersistente));
}

void asignarNuevoIdPaciente() {
  if (idPacienteAsignado) return;

  contadorPacientesPersistente++;
  if (contadorPacientesPersistente == 0 || contadorPacientesPersistente > 99999999UL) {
    contadorPacientesPersistente = 1;
  }

  preferenciasPacientes.putUInt("contador", contadorPacientesPersistente);
  idPacienteActual = formatearIdPaciente(contadorPacientesPersistente);
  idPacienteAsignado = true;

  Serial.print("ID asignado al paciente: ");
  Serial.println(idPacienteActual);
}

void reiniciarIdentificacionPacienteActual() {
  idPacienteActual = "--------";
  idPacienteAsignado = false;
}

// =====================================================
//                   CONTROL POR ETAPAS
// =====================================================
enum EtapaMedicion : uint8_t {
  ETAPA_ESPERANDO_PACIENTE = 0,
  ETAPA_PESO_ALTURA = 1,
  ETAPA_TEMPERATURA = 2,
  ETAPA_CARDIOVASCULAR = 3,
  ETAPA_PRESION = 4,
  ETAPA_FINAL = 5
};

EtapaMedicion etapa = ETAPA_ESPERANDO_PACIENTE;

const unsigned long TIEMPO_TEMPERATURA_ETAPA_MS = 20000UL;
const unsigned long TIEMPO_ESPERA_ENTRE_SENALES_MS = 4000UL;
const bool REINICIO_AUTOMATICO_AL_BAJAR = false;


// =====================================================
//  AMPLIACION ADITIVA: ESTABILIDAD, RESPALDO Y +10 s
// =====================================================
// Ninguna rutina original se elimina. Estas banderas permiten conceder una
// unica ventana adicional de 10 segundos cuando la dispersion o la cantidad
// de datos aun no es suficiente. Si al finalizar persiste una calidad baja,
// se publica el mejor valor fisicamente derivado de las muestras disponibles
// y se identifica internamente como valor de respaldo de baja confianza.
const unsigned long TIEMPO_EXTENSION_ESTABILIDAD_MS = 10000UL;

// GARANTIA DE SALIDA DESPUES DE LA EXTENSION:
// Peso/altura se congelan con el mejor valor medido aun si la dispersion sigue alta.
// Temperatura usa una mediana real de respaldo dentro del rango tecnico del MLX90614.
// MAX30102 intenta BPM/SpO2 con los mejores estimadores y, si hace falta, buffer parcial.
// El lobulo puede usar el IBI real disponible como ultimo respaldo de baja confianza.
// Nunca se introduce un valor clinico fijo inventado: si un sensor no responde
// electricamente o no entrega ninguna muestra fisica util, se mantiene el aviso de fallo.

bool extensionPesoAlturaEvaluada = false;
bool extensionPesoAlturaActiva = false;
bool pesoValorRespaldoForzado = false;
bool alturaValorRespaldoForzado = false;

bool extensionTemperaturaEvaluada = false;
bool extensionTemperaturaActiva = false;
bool temperaturaValorRespaldoForzado = false;

bool extensionMAXEvaluada = false;
bool extensionMAXActiva = false;
bool maxBPMValorRespaldoForzado = false;
bool maxSpO2ValorRespaldoForzado = false;

bool extensionPulsoEvaluada = false;
bool extensionPulsoActiva = false;
bool pulseBPMValorRespaldoForzado = false;


// =====================================================
//      CONTROL SECUENCIAL DE SENSORES CARDIOVASCULARES
// =====================================================
// Los algoritmos, filtros y tiempos internos originales se conservan.
// Esta subetapa evita procesar el MAX30102 y el sensor analogico del
// lobulo al mismo tiempo. Primero se completa el MAX30102, luego existe
// una pausa guiada y finalmente se mide el lobulo durante 20 segundos.
enum SubEtapaCardiovascular : uint8_t {
  SUBETAPA_CARDIO_MAX30102 = 0,
  SUBETAPA_CARDIO_PAUSA_MAX_A_PULSO = 1,
  SUBETAPA_CARDIO_PULSO_LOBULO = 2,
  SUBETAPA_CARDIO_COMPLETA = 3
};

SubEtapaCardiovascular subEtapaCardiovascular = SUBETAPA_CARDIO_MAX30102;
const unsigned long TIEMPO_PAUSA_MAX_A_PULSO_MS = 10000UL;
unsigned long inicioSubEtapaCardiovascular = 0;
bool avisoCambioASensorPulsoMostrado = false;

// =====================================================
//        PAUSA GUIADA ENTRE BLOQUES DE SENSORES
// =====================================================
// Esta pausa no altera los filtros ni los algoritmos de los sensores.
// Solo permite que el paciente retire una zona del cuerpo y coloque la
// siguiente antes de que empiece a correr el tiempo de medicion.
enum DestinoTransicion : uint8_t {
  DESTINO_NINGUNO = 0,
  DESTINO_TEMPERATURA = 1,
  DESTINO_CARDIOVASCULAR = 2,
  DESTINO_PRESION = 3
};

bool transicionEntreSenalesActiva = false;
DestinoTransicion destinoTransicion = DESTINO_NINGUNO;
unsigned long inicioTransicionEntreSenales = 0;
String mensajeTransicionEntreSenales = "Preparando la siguiente medicion.";

// Banderas explicitas para garantizar que cada bloque conserve el ultimo
// resultado aceptado y no vuelva a reemplazarlo durante las etapas siguientes.
bool pesoAlturaCongelados = false;
bool temperaturaCongelada = false;
bool cardiovascularCongelado = false;

// =====================================================
//                   GRAFICAS CONGELABLES
// =====================================================
#define GRAPH_BUFFER_SIZE_ORIGINAL 700
// 25 puntos/s x 30 s = 750 muestras. Se dejan 10 muestras de margen para
// conservar la onda completa del lobulo: 10 s de estabilizacion + 20 s de medicion.
#define GRAPH_BUFFER_SIZE 760

int maxGraph[GRAPH_BUFFER_SIZE];
int pulseGraph[GRAPH_BUFFER_SIZE];
int maxGraphCount = 0;
int pulseGraphCount = 0;

// Ventana visible fija del lobulo: 10 s de estabilizacion + 20 s de medicion.
// Si el algoritmo necesita una extension por calidad, la grafica ya obtenida
// queda congelada y no se desplaza.
const unsigned long PULSE_GRAPH_VISIBLE_MS = 30000UL;
const int PULSE_GRAPH_VISIBLE_POINTS = 750; // 25 puntos/s x 30 s
bool pulseGraficaSesionIniciada = false;
unsigned long pulseGraficaInicioMs = 0; // reloj visual independiente de la validacion del BPM

void limpiarGraficaMAX() {
  maxGraphCount = 0;
  for (int i = 0; i < GRAPH_BUFFER_SIZE; i++) maxGraph[i] = 2048;
}

void limpiarGraficaPulso() {
  pulseGraphCount = 0;
  for (int i = 0; i < GRAPH_BUFFER_SIZE; i++) pulseGraph[i] = 2048;
}

void agregarGraficaMAX(int value) {
  if (maxGraphCount < GRAPH_BUFFER_SIZE) {
    maxGraph[maxGraphCount++] = value;
  } else {
    for (int i = 0; i < GRAPH_BUFFER_SIZE - 1; i++) maxGraph[i] = maxGraph[i + 1];
    maxGraph[GRAPH_BUFFER_SIZE - 1] = value;
  }
}

void agregarGraficaPulso(int value) {
  if (pulseGraphCount < GRAPH_BUFFER_SIZE) {
    pulseGraph[pulseGraphCount++] = value;
  } else {
    for (int i = 0; i < GRAPH_BUFFER_SIZE - 1; i++) pulseGraph[i] = pulseGraph[i + 1];
    pulseGraph[GRAPH_BUFFER_SIZE - 1] = value;
  }
}


// =====================================================
//                    PROTOTIPOS GLOBALES
// =====================================================
void prepararMedicionAltura();
void actualizarAltura();
void finalizarMedicionAltura();
void iniciarEtapaTemperatura();
void actualizarEtapaTemperatura();
void iniciarEtapaCardiovascular();
void pulse_prepararMedicion();
void calcularPresionPTT();
void reiniciarSistemaCompleto();
void iniciarEsperaEntreSenales(DestinoTransicion destino, const String &mensaje);
void actualizarEsperaEntreSenales();
uint8_t obtenerSegundosRestantesTransicion();
String clasificacionTriaje();
String codigoColorTriaje();
String motivoClasificacionTriaje();
String nombreSubEtapaCardiovascular();
uint8_t obtenerSegundosRestantesSubEtapaCardio();
void iniciarSubEtapaPulsoLobulo();


// =====================================================
//     PROTOTIPOS DE INTERNET Y PUBLICACION REMOTA
// =====================================================
bool configuracionServidorRemotoCompleta();
void inicializarConfiguracionWiFiInternet();
void guardarConfiguracionWiFiInternet(const String &ssid, const String &clave);
void iniciarWiFiInternet();
void mantenerWiFiInternet();
void handleGuardarWiFiInternet();
void handleGuardarEdad();
void reiniciarEstadoServidorRemoto();
String obtenerEstadoServidorRemotoTexto();
String construirJsonResultadoRemoto();
bool enviarResultadoAlServidorRemoto();
void actualizarServidorRemoto();
void handleEstadoNube();
void handleReenviarNube();


// =====================================================
//  PROTOTIPOS AGREGADOS: ID, FILTRO DE OREJA Y BPM UNICO
// =====================================================
void inicializarIdentificacionPacientes();
void asignarNuevoIdPaciente();
void reiniciarIdentificacionPacienteActual();
void pulse_resetFiltroSenalMejorada();
float pulse_filtrarSenalOrejaMejorada(float entrada);
void pulse_resetFiltroBPMMejorado();
void pulse_actualizarBPMMejorado();
void reiniciarBPMUnificado();
void actualizarBPMUnificado();
float obtenerBPMUnificado();
bool obtenerBPMUnificadoValido();
String obtenerFuenteBPMUnificado();

// Seleccion final no destructiva entre MAX30102 y lobulo.
float calcularFiabilidadBPMMAXFinal();
float calcularFiabilidadBPMPulsoFinal();
void congelarFiabilidadBPMMAX();
void congelarFiabilidadBPMPulso();
bool seleccionarBPMFinalPorFiabilidad();

// Seleccion interna del sensor de pulso: conserva la lectura BPM con mayor fiabilidad.
void pulse_resetSeleccionMayorFiabilidad();
float pulse_calcularFiabilidadInstantanea(float bpmCandidato);
void pulse_evaluarMejorLecturaPorFiabilidad();

// =====================================================
//  PROTOTIPOS DE RESPALDO PARA BPM, GRAFICA Y PTT REAL
// =====================================================
// Estos bloques se agregan como estimadores secundarios. No eliminan
// los filtros ni los algoritmos originales del MAX30102 o del sensor
// analogico; solamente recuperan una lectura cuando el metodo principal
// no alcanza a validarla dentro de los 20 segundos disponibles.
void max_resetFallbackBPM();
void max_procesarFallbackBeat(uint32_t ir);
float max_promedioFallbackBPM();
void pulse_resetAutocorrelacion();
void pulse_guardarMuestraAutocorrelacion(float muestra);
float pulse_calcularBPMAutocorrelacion(bool &ok);
void pulse_resetCambioRitmoPersistente();
bool pulse_confirmarCambioRitmoPorRepeticion(unsigned long picoActualUs, float bpmBase, float &bpmConfirmado);
bool pulse_cambioRitmoConfirmadoReciente();
void pulse_resetSalidaBPMEstable();
float pulse_aplicarSuavizadoSalidaBPM(float entrada);
bool pulse_detectarDoblePicoAlternante(float &bpmCorregido, float &calidad);
void reiniciarEstimacionPTTIntersensor();
void registrarPicoMaxParaPTT(unsigned long tiempoPico);
void registrarPicoPulsoParaPTT(unsigned long tiempoPico);
float calcularPTTIntersensorRobusto(bool &ok, float &desviacion);


// =====================================================
//  PROTOTIPOS ADITIVOS DE ESTABILIDAD Y RESPALDO
// =====================================================
void peso_resetFiltroRobusto();
void peso_guardarMuestraRobusta(float lecturaRaw);
bool peso_medicionEstable();
bool altura_medicionEstable();
bool evaluarExtensionPesoAltura();

bool max_medicionSuficientementeEstable();
float max_obtenerBPMRespaldoForzado();
float max_obtenerSpO2RespaldoForzado();
void max_resetAutocorrelacionExtendida();
void max_guardarMuestraAutocorrelacionExtendida(float muestra);

bool pulse_medicionSuficientementeEstable();
float pulse_obtenerBPMRespaldoForzado();
float pulse_mezclarMorfologiaPPG(float valorRealEscalado);
void pulse_agregarGraficaMorfologicaAvanzada();

// =====================================================
//                 HX711 - BALANZA DIGITAL
// =====================================================
HX711 balanza;

float FACTOR_CALIBRACION = -21000.0f;
const float OFFSET_PESO_KG = 24.0f;

const uint8_t MUESTRAS_HX711 = 3;
const unsigned long INTERVALO_LECTURA_MS = 220;
const float ALPHA_LENTO = 0.06f;
const float ALPHA_RAPIDO = 0.40f;
const float UMBRAL_CAMBIO_RAPIDO_KG = 1.50f;
const float BANDA_MUERTA_KG = 0.10f;
const float PASO_REDONDEO_KG = 0.05f;
const float ZONA_CERO_KG = 0.10f;

const unsigned long TIEMPO_MEDICION_MS = 15000UL;
const unsigned long VENTANA_PROMEDIO_FINAL_MS = 2000UL;
const float UMBRAL_INICIO_MEDICION_KG = 5.0f;
const float UMBRAL_RETIRO_KG = 3.0f;
const unsigned long TIEMPO_CONFIRMACION_RETIRO_MS = 1500UL;

float alturaMetros = 0.0f;
float pesoFiltrado = 0.0f;
float pesoEstable = 0.0f;
float pesoFinal = 0.0f;
float imcFinal = 0.0f;
String estadoIMCFinal = "--";


// =====================================================
//       FILTRO ROBUSTO ADITIVO PARA HX711
// =====================================================
// Mediana + MAD sobre las lecturas crudas del HX711. El filtro original
// exponencial y la banda muerta siguen activos; este estimador se usa como
// referencia estable para impedir que un movimiento aislado altere el peso.
#define PESO_ROBUSTO_N 15
float pesoRobustoBuffer[PESO_ROBUSTO_N];
int pesoRobustoCount = 0;
int pesoRobustoIndex = 0;
float pesoRobustoRaw = 0.0f;
bool pesoRobustoDisponible = false;
float pesoRobustoDesviacionKg = 999.0f;
float pesoRobustoRangoKg = 999.0f;

void peso_ordenarLocal(float datos[], int n) {
  for (int i = 0; i < n - 1; i++) {
    for (int j = i + 1; j < n; j++) {
      if (datos[j] < datos[i]) {
        float t = datos[i]; datos[i] = datos[j]; datos[j] = t;
      }
    }
  }
}

void peso_resetFiltroRobusto() {
  pesoRobustoCount = 0;
  pesoRobustoIndex = 0;
  pesoRobustoRaw = 0.0f;
  pesoRobustoDisponible = false;
  pesoRobustoDesviacionKg = 999.0f;
  pesoRobustoRangoKg = 999.0f;
  for (int i = 0; i < PESO_ROBUSTO_N; i++) pesoRobustoBuffer[i] = 0.0f;
}

void peso_guardarMuestraRobusta(float lecturaRaw) {
  if (!isfinite(lecturaRaw) || lecturaRaw < -300.0f || lecturaRaw > 300.0f) return;

  pesoRobustoBuffer[pesoRobustoIndex] = lecturaRaw;
  pesoRobustoIndex++;
  if (pesoRobustoIndex >= PESO_ROBUSTO_N) pesoRobustoIndex = 0;
  if (pesoRobustoCount < PESO_ROBUSTO_N) pesoRobustoCount++;

  float ordenados[PESO_ROBUSTO_N];
  for (int i = 0; i < pesoRobustoCount; i++) ordenados[i] = pesoRobustoBuffer[i];
  peso_ordenarLocal(ordenados, pesoRobustoCount);

  float mediana = (pesoRobustoCount % 2 == 0) ?
                  0.5f * (ordenados[pesoRobustoCount / 2 - 1] + ordenados[pesoRobustoCount / 2]) :
                  ordenados[pesoRobustoCount / 2];

  float desviaciones[PESO_ROBUSTO_N];
  for (int i = 0; i < pesoRobustoCount; i++) desviaciones[i] = fabsf(pesoRobustoBuffer[i] - mediana);
  peso_ordenarLocal(desviaciones, pesoRobustoCount);
  float mad = (pesoRobustoCount % 2 == 0) ?
              0.5f * (desviaciones[pesoRobustoCount / 2 - 1] + desviaciones[pesoRobustoCount / 2]) :
              desviaciones[pesoRobustoCount / 2];

  float tolerancia = max(0.12f, 3.0f * 1.4826f * mad);
  float suma = 0.0f;
  int usados = 0;
  float minimo = 9999.0f;
  float maximo = -9999.0f;
  for (int i = 0; i < pesoRobustoCount; i++) {
    float v = pesoRobustoBuffer[i];
    if (fabsf(v - mediana) <= tolerancia) {
      suma += v;
      usados++;
      if (v < minimo) minimo = v;
      if (v > maximo) maximo = v;
    }
  }

  float objetivo = (usados > 0) ? (suma / (float)usados) : mediana;
  if (!pesoRobustoDisponible) pesoRobustoRaw = objetivo;
  else pesoRobustoRaw += 0.18f * (objetivo - pesoRobustoRaw);
  pesoRobustoDisponible = true;

  float cuadrados = 0.0f;
  if (usados > 1) {
    for (int i = 0; i < pesoRobustoCount; i++) {
      float v = pesoRobustoBuffer[i];
      if (fabsf(v - mediana) <= tolerancia) {
        float d = v - objetivo;
        cuadrados += d * d;
      }
    }
    pesoRobustoDesviacionKg = sqrtf(cuadrados / (float)usados);
    pesoRobustoRangoKg = maximo - minimo;
  } else {
    pesoRobustoDesviacionKg = 999.0f;
    pesoRobustoRangoKg = 999.0f;
  }
}

bool peso_medicionEstable() {
  return pesoRobustoDisponible && pesoRobustoCount >= 8 &&
         pesoRobustoDesviacionKg <= 0.30f && pesoRobustoRangoKg <= 0.90f;
}

bool hx711Disponible = false;
bool filtroInicializado = false;
bool pesoEstableInicializado = false;
bool medicionActiva = false;
bool pesoFinalListo = false;

unsigned long ultimaLecturaSensor = 0;
unsigned long ultimaLecturaValida = 0;
unsigned long inicioMedicion = 0;
unsigned long inicioRetiro = 0;

float sumaPesoFinal = 0.0f;
uint16_t cantidadPesoFinal = 0;

String clasificarIMC(float imc) {
  if (imc <= 0.0f) return "--";
  if (imc < 18.5f) return "Bajo peso";
  if (imc < 25.0f) return "Normal";
  if (imc < 30.0f) return "Sobrepeso";
  return "Obesidad";
}

float redondearPeso(float peso) {
  return roundf(peso / PASO_REDONDEO_KG) * PASO_REDONDEO_KG;
}

float obtenerPesoCorregidoActual() {
  if (!filtroInicializado || !pesoEstableInicializado) return 0.0f;

  float pesoCorregido = pesoEstable - OFFSET_PESO_KG;
  if (!isfinite(pesoCorregido) || pesoCorregido < 0.0f) pesoCorregido = 0.0f;
  if (pesoRobustoDisponible) {
    float robustoCorregido = pesoRobustoRaw - OFFSET_PESO_KG;
    if (isfinite(robustoCorregido) && robustoCorregido >= 0.0f) {
      pesoCorregido = 0.72f * robustoCorregido + 0.28f * pesoCorregido;
    }
  }

  return pesoCorregido;
}

float obtenerPesoParaMostrar() {
  if (pesoFinalListo) return pesoFinal;
  if (medicionActiva) return obtenerPesoCorregidoActual();
  return 0.0f;
}

uint8_t obtenerSegundosRestantes() {
  if (!medicionActiva) return 0;
  unsigned long transcurrido = millis() - inicioMedicion;
  if (extensionPesoAlturaActiva) {
    unsigned long limiteExtendido = TIEMPO_MEDICION_MS + TIEMPO_EXTENSION_ESTABILIDAD_MS;
    if (transcurrido >= limiteExtendido) return 0;
    return (uint8_t)((limiteExtendido - transcurrido + 999UL) / 1000UL);
  }
  if (transcurrido >= TIEMPO_MEDICION_MS) return 0;
  unsigned long restante = TIEMPO_MEDICION_MS - transcurrido;
  return (restante + 999UL) / 1000UL;
}

void reiniciarEstadoMedicion() {
  medicionActiva = false;
  pesoFinalListo = false;
  pesoFinal = 0.0f;
  imcFinal = 0.0f;
  estadoIMCFinal = "--";
  inicioMedicion = 0;
  inicioRetiro = 0;
  sumaPesoFinal = 0.0f;
  cantidadPesoFinal = 0;
}

void reiniciarFiltros() {
  pesoFiltrado = 0.0f;
  pesoEstable = 0.0f;
  filtroInicializado = false;
  pesoEstableInicializado = false;
  peso_resetFiltroRobusto();
  reiniciarEstadoMedicion();
}

void actualizarEstadoMedicion() {
  float pesoActual = obtenerPesoCorregidoActual();
  unsigned long ahora = millis();

  // BLOQUEO AGREGADO: la secuencia automatica no puede comenzar hasta que
  // la edad haya sido registrada desde la interfaz web.
  if (etapa == ETAPA_ESPERANDO_PACIENTE && !edadPacienteConfirmada) {
    return;
  }

  if (!medicionActiva && !pesoFinalListo &&
      etapa == ETAPA_ESPERANDO_PACIENTE &&
      pesoActual >= UMBRAL_INICIO_MEDICION_KG) {
    medicionActiva = true;
    etapa = ETAPA_PESO_ALTURA;
    asignarNuevoIdPaciente();
    inicioMedicion = ahora;
    inicioRetiro = 0;
    sumaPesoFinal = 0.0f;
    cantidadPesoFinal = 0;
    prepararMedicionAltura();
    extensionPesoAlturaEvaluada = false;
    extensionPesoAlturaActiva = false;
    pesoValorRespaldoForzado = false;
    alturaValorRespaldoForzado = false;
    peso_resetFiltroRobusto();

    Serial.println();
    Serial.println("Persona detectada. Iniciando peso y estatura durante 15 segundos...");
  }

  if (medicionActiva) {
    unsigned long transcurrido = ahora - inicioMedicion;

    if (pesoActual < UMBRAL_RETIRO_KG) {
      Serial.println("Medicion cancelada: se retiro el peso antes de terminar.");
      reiniciarEstadoMedicion();
      etapa = ETAPA_ESPERANDO_PACIENTE;
      prepararMedicionAltura();
      return;
    }

    if (transcurrido >= (TIEMPO_MEDICION_MS - VENTANA_PROMEDIO_FINAL_MS)) {
      sumaPesoFinal += pesoActual;
      cantidadPesoFinal++;
    }

    if (transcurrido >= TIEMPO_MEDICION_MS && !extensionPesoAlturaEvaluada) {
      extensionPesoAlturaEvaluada = true;
      extensionPesoAlturaActiva = !evaluarExtensionPesoAltura();
      if (extensionPesoAlturaActiva) {
        Serial.println("Peso/altura aun dispersos. Se agregan 10 segundos para estabilizar.");
        return;
      }
    }

    if (extensionPesoAlturaActiva &&
        transcurrido < TIEMPO_MEDICION_MS + TIEMPO_EXTENSION_ESTABILIDAD_MS) {
      return;
    }

    // Si se consumieron los +10 s y aun hay dispersion, se conserva de todos
    // modos el mejor valor fisicamente medido. Las banderas solo informan que
    // el resultado fue forzado por baja confianza; no alteran el valor.
    if (extensionPesoAlturaActiva &&
        transcurrido >= TIEMPO_MEDICION_MS + TIEMPO_EXTENSION_ESTABILIDAD_MS &&
        !evaluarExtensionPesoAltura()) {
      pesoValorRespaldoForzado = true;
      alturaValorRespaldoForzado = true;
    }

    if (transcurrido >= TIEMPO_MEDICION_MS) {
      if (cantidadPesoFinal > 0) pesoFinal = sumaPesoFinal / cantidadPesoFinal;
      else pesoFinal = pesoActual;

      pesoFinal = redondearPeso(pesoFinal);
      if ((!isfinite(pesoFinal) || pesoFinal <= 0.0f) && pesoRobustoDisponible) {
        pesoFinal = redondearPeso(max(0.0f, pesoRobustoRaw - OFFSET_PESO_KG));
        pesoValorRespaldoForzado = true;
      }
      medicionActiva = false;
      pesoFinalListo = true;
      inicioRetiro = 0;

      Serial.print("Peso final registrado: ");
      Serial.print(pesoFinal, 2);
      Serial.println(" kg");
    }
  }

  // Se conserva el reinicio automatico original como opcion configurable.
  if (pesoFinalListo && REINICIO_AUTOMATICO_AL_BAJAR && etapa == ETAPA_FINAL) {
    if (pesoActual <= UMBRAL_RETIRO_KG) {
      if (inicioRetiro == 0) inicioRetiro = ahora;
      if (ahora - inicioRetiro >= TIEMPO_CONFIRMACION_RETIRO_MS) {
        Serial.println("Balanza libre. Preparando una nueva medicion.");
        reiniciarSistemaCompleto();
      }
    } else {
      inicioRetiro = 0;
    }
  }
}

void actualizarPeso() {
  if (millis() - ultimaLecturaSensor < INTERVALO_LECTURA_MS) return;
  ultimaLecturaSensor = millis();

  if (!balanza.is_ready()) {
    if (millis() - ultimaLecturaValida > 2500UL) hx711Disponible = false;
    return;
  }

  float lectura = balanza.get_units(MUESTRAS_HX711);

  if (!isfinite(lectura) || lectura < -300.0f || lectura > 300.0f) return;

  peso_guardarMuestraRobusta(lectura);

  hx711Disponible = true;
  ultimaLecturaValida = millis();

  if (fabsf(lectura) < ZONA_CERO_KG) lectura = 0.0f;

  if (!filtroInicializado) {
    pesoFiltrado = lectura;
    filtroInicializado = true;
  } else {
    float diferencia = fabsf(lectura - pesoFiltrado);
    float alpha = (diferencia >= UMBRAL_CAMBIO_RAPIDO_KG) ? ALPHA_RAPIDO : ALPHA_LENTO;
    pesoFiltrado = (alpha * lectura) + ((1.0f - alpha) * pesoFiltrado);
  }

  float pesoRedondeado = redondearPeso(pesoFiltrado);

  if (!pesoEstableInicializado) {
    pesoEstable = pesoRedondeado;
    pesoEstableInicializado = true;
  } else {
    float variacion = fabsf(pesoRedondeado - pesoEstable);
    if (variacion >= (BANDA_MUERTA_KG - 0.001f)) pesoEstable = pesoRedondeado;
  }

  if (fabsf(pesoEstable) < ZONA_CERO_KG) pesoEstable = 0.0f;

  actualizarEstadoMedicion();
}

// =====================================================
//                   HC-SR04 - ESTATURA
// =====================================================
float alturaSensor = 210.0f;
float ultimaDistancia = 0.0f;
float ultimaAlturaPersona = 0.0f;
float alturaFinalCM = 0.0f;
bool alturaFinalDisponible = false;

#define ALTURA_BUFFER_MAX 60
float alturaMuestras[ALTURA_BUFFER_MAX];
int alturaMuestrasCount = 0;
unsigned long ultimaMedicionAltura = 0;


// =====================================================
//        FILTRO ROBUSTO ADITIVO PARA HC-SR04
// =====================================================
#define ALTURA_DISTANCIA_ROBUSTA_N 7
float alturaDistanciaRobustaBuffer[ALTURA_DISTANCIA_ROBUSTA_N];
int alturaDistanciaRobustaCount = 0;
int alturaDistanciaRobustaIndex = 0;
float alturaDistanciaFiltrada = 0.0f;
bool alturaDistanciaFiltradaDisponible = false;
float alturaDesviacionFinalCM = 999.0f;

void altura_resetFiltroDistanciaRobusta() {
  alturaDistanciaRobustaCount = 0;
  alturaDistanciaRobustaIndex = 0;
  alturaDistanciaFiltrada = 0.0f;
  alturaDistanciaFiltradaDisponible = false;
  alturaDesviacionFinalCM = 999.0f;
  for (int i = 0; i < ALTURA_DISTANCIA_ROBUSTA_N; i++) alturaDistanciaRobustaBuffer[i] = 0.0f;
}

float altura_filtrarDistanciaRobusta(float distancia) {
  if (!isfinite(distancia) || distancia < 2.0f || distancia > alturaSensor) return distancia;

  alturaDistanciaRobustaBuffer[alturaDistanciaRobustaIndex] = distancia;
  alturaDistanciaRobustaIndex++;
  if (alturaDistanciaRobustaIndex >= ALTURA_DISTANCIA_ROBUSTA_N) alturaDistanciaRobustaIndex = 0;
  if (alturaDistanciaRobustaCount < ALTURA_DISTANCIA_ROBUSTA_N) alturaDistanciaRobustaCount++;

  float copia[ALTURA_DISTANCIA_ROBUSTA_N];
  for (int i = 0; i < alturaDistanciaRobustaCount; i++) copia[i] = alturaDistanciaRobustaBuffer[i];
  for (int i = 0; i < alturaDistanciaRobustaCount - 1; i++) {
    for (int j = i + 1; j < alturaDistanciaRobustaCount; j++) {
      if (copia[j] < copia[i]) { float t = copia[i]; copia[i] = copia[j]; copia[j] = t; }
    }
  }
  float mediana = (alturaDistanciaRobustaCount % 2 == 0) ?
                  0.5f * (copia[alturaDistanciaRobustaCount / 2 - 1] + copia[alturaDistanciaRobustaCount / 2]) :
                  copia[alturaDistanciaRobustaCount / 2];

  if (!alturaDistanciaFiltradaDisponible) alturaDistanciaFiltrada = mediana;
  else {
    float delta = mediana - alturaDistanciaFiltrada;
    if (delta > 3.0f) delta = 3.0f;
    if (delta < -3.0f) delta = -3.0f;
    alturaDistanciaFiltrada += 0.45f * delta;
  }
  alturaDistanciaFiltradaDisponible = true;
  return alturaDistanciaFiltrada;
}

float medirDistanciaCM() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duracion = pulseIn(ECHO_PIN, HIGH, 30000);

  if (duracion == 0) {
    Serial.println("No se detecto objeto con HC-SR04");
    return alturaSensor;
  }

  float distancia = duracion * 0.0343f / 2.0f;
  return distancia;
}

void prepararMedicionAltura() {
  alturaMuestrasCount = 0;
  alturaFinalCM = 0.0f;
  alturaFinalDisponible = false;
  ultimaDistancia = 0.0f;
  ultimaAlturaPersona = 0.0f;
  ultimaMedicionAltura = 0;
  for (int i = 0; i < ALTURA_BUFFER_MAX; i++) alturaMuestras[i] = 0.0f;
  altura_resetFiltroDistanciaRobusta();
}

void actualizarAltura() {
  if (etapa != ETAPA_PESO_ALTURA) return;
  if (millis() - ultimaMedicionAltura < 250UL) return;
  ultimaMedicionAltura = millis();

  float distancia = medirDistanciaCM();
  distancia = altura_filtrarDistanciaRobusta(distancia);
  float alturaPersona = alturaSensor - distancia;
  if (alturaPersona < 0.0f) alturaPersona = 0.0f;

  ultimaDistancia = distancia;
  ultimaAlturaPersona = alturaPersona;

  if (distancia >= 2.0f && distancia <= 170.0f &&
      alturaPersona >= 50.0f && alturaPersona <= 220.0f) {
    if (alturaMuestrasCount < ALTURA_BUFFER_MAX) {
      alturaMuestras[alturaMuestrasCount++] = alturaPersona;
    } else {
      for (int i = 0; i < ALTURA_BUFFER_MAX - 1; i++) alturaMuestras[i] = alturaMuestras[i + 1];
      alturaMuestras[ALTURA_BUFFER_MAX - 1] = alturaPersona;
    }
  }

  Serial.print("Distancia sensor-cabeza: ");
  Serial.print(distancia, 1);
  Serial.print(" cm | Altura estimada: ");
  Serial.print(alturaPersona, 1);
  Serial.println(" cm");
}

void ordenarAlturas(float datos[], int n) {
  for (int i = 0; i < n - 1; i++) {
    for (int j = i + 1; j < n; j++) {
      if (datos[j] < datos[i]) {
        float t = datos[i];
        datos[i] = datos[j];
        datos[j] = t;
      }
    }
  }
}

void finalizarMedicionAltura() {
  if (alturaMuestrasCount <= 0 && ultimaAlturaPersona >= 50.0f && ultimaAlturaPersona <= 220.0f) {
    alturaMuestras[0] = ultimaAlturaPersona;
    alturaMuestrasCount = 1;
    alturaValorRespaldoForzado = true;
  }
  if (alturaMuestrasCount <= 0) {
    alturaFinalDisponible = false;
    alturaFinalCM = 0.0f;
    alturaMetros = 0.0f;
    return;
  }

  float copia[ALTURA_BUFFER_MAX];
  for (int i = 0; i < alturaMuestrasCount; i++) copia[i] = alturaMuestras[i];
  ordenarAlturas(copia, alturaMuestrasCount);

  int recorte = (alturaMuestrasCount >= 10) ? (int)(alturaMuestrasCount * 0.20f) : 0;
  int inicio = recorte;
  int fin = alturaMuestrasCount - recorte;
  if (fin <= inicio) { inicio = 0; fin = alturaMuestrasCount; }

  float suma = 0.0f;
  int cantidad = 0;
  for (int i = inicio; i < fin; i++) {
    suma += copia[i];
    cantidad++;
  }

  alturaFinalCM = (cantidad > 0) ? suma / cantidad : copia[alturaMuestrasCount / 2];
  alturaFinalDisponible = (alturaFinalCM >= 50.0f && alturaFinalCM <= 220.0f);
  alturaMetros = alturaFinalDisponible ? alturaFinalCM / 100.0f : 0.0f;

  if (alturaMuestrasCount >= 3) {
    float medianaAltura = copia[alturaMuestrasCount / 2];
    float sumaRobusta = 0.0f;
    int usadosRobustos = 0;
    float cuadradosRobustos = 0.0f;
    for (int i = 0; i < alturaMuestrasCount; i++) {
      if (fabsf(alturaMuestras[i] - medianaAltura) <= 2.5f) {
        sumaRobusta += alturaMuestras[i];
        usadosRobustos++;
      }
    }
    if (usadosRobustos >= 2) {
      float promedioRobusto = sumaRobusta / (float)usadosRobustos;
      for (int i = 0; i < alturaMuestrasCount; i++) {
        if (fabsf(alturaMuestras[i] - medianaAltura) <= 2.5f) {
          float d = alturaMuestras[i] - promedioRobusto;
          cuadradosRobustos += d * d;
        }
      }
      alturaDesviacionFinalCM = sqrtf(cuadradosRobustos / (float)usadosRobustos);
      alturaFinalCM = 0.75f * promedioRobusto + 0.25f * alturaFinalCM;
      alturaFinalDisponible = (alturaFinalCM >= 50.0f && alturaFinalCM <= 220.0f);
      alturaMetros = alturaFinalDisponible ? alturaFinalCM / 100.0f : 0.0f;
    }
  }

  if (pesoFinalListo && alturaMetros >= 0.50f) {
    imcFinal = pesoFinal / (alturaMetros * alturaMetros);
    estadoIMCFinal = clasificarIMC(imcFinal);
    estadoIMCFinal = "Informativo: no interviene en el triaje";
  } else {
    imcFinal = 0.0f;
    estadoIMCFinal = "--";
  }

  Serial.println("====================================");
  Serial.print("Estatura final: ");
  if (alturaFinalDisponible) Serial.print(roundf(alturaFinalCM), 0); else Serial.print("--");
  Serial.println(" cm");
  Serial.print("IMC final: ");
  if (imcFinal > 0) Serial.println(imcFinal, 2); else Serial.println("--");
  Serial.println("====================================");
}


bool altura_medicionEstable() {
  if (alturaMuestrasCount < 8) return false;
  float copiaLocal[ALTURA_BUFFER_MAX];
  for (int i = 0; i < alturaMuestrasCount; i++) copiaLocal[i] = alturaMuestras[i];
  ordenarAlturas(copiaLocal, alturaMuestrasCount);
  float mediana = copiaLocal[alturaMuestrasCount / 2];
  float suma = 0.0f;
  int usados = 0;
  for (int i = 0; i < alturaMuestrasCount; i++) {
    if (fabsf(alturaMuestras[i] - mediana) <= 2.5f) {
      suma += alturaMuestras[i];
      usados++;
    }
  }
  if (usados < 5) return false;
  float promedio = suma / (float)usados;
  float cuadrados = 0.0f;
  for (int i = 0; i < alturaMuestrasCount; i++) {
    if (fabsf(alturaMuestras[i] - mediana) <= 2.5f) {
      float d = alturaMuestras[i] - promedio;
      cuadrados += d * d;
    }
  }
  float desviacion = sqrtf(cuadrados / (float)usados);
  return desviacion <= 1.20f;
}

bool evaluarExtensionPesoAltura() {
  bool pesoOK = peso_medicionEstable();
  bool alturaOK = altura_medicionEstable();
  Serial.print("Estabilidad peso: "); Serial.print(pesoOK ? "OK" : "INSUFICIENTE");
  Serial.print(" | desviacion kg: "); Serial.print(pesoRobustoDesviacionKg, 3);
  Serial.print(" | Estabilidad altura: "); Serial.println(alturaOK ? "OK" : "INSUFICIENTE");
  return pesoOK && alturaOK;
}

// =====================================================
//                  MLX90614 - TEMPERATURA
// =====================================================
Adafruit_MLX90614 mlx = Adafruit_MLX90614();
bool mlxDetectado = false;
float OFFSET_CALIBRACION = 0.0f;

const int NUM_MUESTRAS = 35;
const int DELAY_MUESTRA_MS = 70;
const unsigned long INTERVALO_MEDICION_MS = 3000UL;

const float TEMP_MIN_APROX = 29.0f;
const float TEMP_MAX_APROX = 46.0f;
const float DELTA_MIN_MALA = 0.3f;
const float DELTA_IDEAL = 3.0f;
const float RANGO_MAX_APROX = 4.0f;
const int TOTAL_LECTURAS_VALIDAS = 3;
const int MIN_MUESTRAS_VALIDAS = 20;

enum CalidadLectura {
  LECTURA_MALA,
  LECTURA_APROXIMADA
};

struct ResultadoTemperatura {
  float tempAmbiente;
  float tempCorporal;
  float rangoMuestras;
  float diferenciaAmbiente;
  float fiabilidad;
  CalidadLectura calidad;
};


void ordenar(float datos[], int n);
ResultadoTemperatura leerTemperaturaFiltrada();
String obtenerEstadoTemperatura(float tempCorporal);

bool tempActualDisponible = false;
bool tempFinalDisponible = false;
bool medicionFinalizadaWeb = false;
float tempActual = 0.0f;
float fiabilidadActual = 0.0f;
float tempFinal = 0.0f;
float fiabilidadFinal = 0.0f;
float tempAmbienteFinal = 0.0f;
int contadorLecturasWeb = 0;
String estadoTemperaturaWeb = "Esperando medicion";
String mensajeTemperaturaWeb = "Sistema iniciado";

unsigned long inicioEtapaTemperatura = 0;
unsigned long ultimaMedicionTemperatura = 0;
bool primeraMedicionTemperatura = true;
ResultadoTemperatura mejorLecturaTemperatura;
float mayorFiabilidadTemperatura = -1.0f;
int totalLecturasTemperaturaValidas = 0;


// =====================================================
//      CONSOLIDACION ROBUSTA ADITIVA DE TEMPERATURA
// =====================================================
#define TEMP_ROBUSTA_N 12
float tempRobustaBuffer[TEMP_ROBUSTA_N];
float tempRobustaFiabilidad[TEMP_ROBUSTA_N];
float tempRobustaAmbiente[TEMP_ROBUSTA_N];
int tempRobustaCount = 0;
int tempRobustaIndex = 0;
float tempRobustaDispersion = 999.0f;

// Respaldo fisico de temperatura. Guarda lecturas REALES del MLX90614 aunque
// no cumplan todos los criterios de calidad de la lectura principal. Se usa
// solamente para evitar perder el valor numerico por movimiento/distancia.
// No se inventan temperaturas si el sensor no entrega ninguna lectura finita.
#define TEMP_FISICA_N 48
float tempFisicaObjeto[TEMP_FISICA_N];
float tempFisicaAmbiente[TEMP_FISICA_N];
int tempFisicaCount = 0;
int tempFisicaIndex = 0;

void temperatura_resetFisica() {
  tempFisicaCount = 0;
  tempFisicaIndex = 0;
  for (int i = 0; i < TEMP_FISICA_N; i++) {
    tempFisicaObjeto[i] = 0.0f;
    tempFisicaAmbiente[i] = 0.0f;
  }
}

void temperatura_guardarFisica(float objetoC, float ambienteC) {
  if (!isfinite(objetoC) || !isfinite(ambienteC)) return;
  // Ventana tecnica amplia SOLO para mostrar una lectura instantanea mientras
  // la etapa de temperatura esta activa. No fija ni inventa el resultado final.
  if (objetoC < 20.0f || objetoC > 50.0f) return;
  if (ambienteC < -10.0f || ambienteC > 60.0f) return;

  // Solicitud de interfaz: durante ETAPA_TEMPERATURA debe existir un valor
  // numerico siempre que el MLX90614 este entregando una lectura fisica real.
  // Esta lectura en vivo NO se convierte automaticamente en resultado final.
  if (etapa == ETAPA_TEMPERATURA) {
    tempActual = objetoC;
    tempActualDisponible = true;
  }

  tempFisicaObjeto[tempFisicaIndex] = objetoC;
  tempFisicaAmbiente[tempFisicaIndex] = ambienteC;
  tempFisicaIndex++;
  if (tempFisicaIndex >= TEMP_FISICA_N) tempFisicaIndex = 0;
  if (tempFisicaCount < TEMP_FISICA_N) tempFisicaCount++;
}

bool temperatura_obtenerFisicaMediana(float &objetoC, float &ambienteC) {
  objetoC = 0.0f;
  ambienteC = 0.0f;
  if (tempFisicaCount <= 0) return false;

  float objetos[TEMP_FISICA_N];
  float ambientes[TEMP_FISICA_N];
  for (int i = 0; i < tempFisicaCount; i++) {
    objetos[i] = tempFisicaObjeto[i];
    ambientes[i] = tempFisicaAmbiente[i];
  }
  ordenar(objetos, tempFisicaCount);
  ordenar(ambientes, tempFisicaCount);
  objetoC = objetos[tempFisicaCount / 2];
  ambienteC = ambientes[tempFisicaCount / 2];
  return isfinite(objetoC) && objetoC >= 20.0f && objetoC <= 50.0f;
}

void temperatura_resetRobusta() {
  tempRobustaCount = 0;
  tempRobustaIndex = 0;
  tempRobustaDispersion = 999.0f;
  for (int i = 0; i < TEMP_ROBUSTA_N; i++) {
    tempRobustaBuffer[i] = 0.0f;
    tempRobustaFiabilidad[i] = 0.0f;
    tempRobustaAmbiente[i] = 0.0f;
  }
}

void temperatura_guardarMuestraRobusta(const ResultadoTemperatura &lectura) {
  if (lectura.calidad == LECTURA_MALA || !isfinite(lectura.tempCorporal)) return;
  tempRobustaBuffer[tempRobustaIndex] = lectura.tempCorporal;
  tempRobustaFiabilidad[tempRobustaIndex] = max(1.0f, lectura.fiabilidad);
  tempRobustaAmbiente[tempRobustaIndex] = lectura.tempAmbiente;
  tempRobustaIndex++;
  if (tempRobustaIndex >= TEMP_ROBUSTA_N) tempRobustaIndex = 0;
  if (tempRobustaCount < TEMP_ROBUSTA_N) tempRobustaCount++;
}

bool temperatura_calcularRobusta(float &temperatura, float &ambiente, float &fiabilidad) {
  temperatura = 0.0f; ambiente = 0.0f; fiabilidad = 0.0f;
  if (tempRobustaCount <= 0) return false;

  float ordenados[TEMP_ROBUSTA_N];
  for (int i = 0; i < tempRobustaCount; i++) ordenados[i] = tempRobustaBuffer[i];
  ordenar(ordenados, tempRobustaCount);
  float mediana = (tempRobustaCount % 2 == 0) ?
                  0.5f * (ordenados[tempRobustaCount / 2 - 1] + ordenados[tempRobustaCount / 2]) :
                  ordenados[tempRobustaCount / 2];

  float desviaciones[TEMP_ROBUSTA_N];
  for (int i = 0; i < tempRobustaCount; i++) desviaciones[i] = fabsf(tempRobustaBuffer[i] - mediana);
  ordenar(desviaciones, tempRobustaCount);
  float mad = (tempRobustaCount % 2 == 0) ?
              0.5f * (desviaciones[tempRobustaCount / 2 - 1] + desviaciones[tempRobustaCount / 2]) :
              desviaciones[tempRobustaCount / 2];
  tempRobustaDispersion = 1.4826f * mad;

  float tolerancia = max(0.25f, 3.0f * tempRobustaDispersion);
  double sumaT = 0.0, sumaA = 0.0, sumaP = 0.0, sumaF = 0.0;
  int usados = 0;
  for (int i = 0; i < tempRobustaCount; i++) {
    if (fabsf(tempRobustaBuffer[i] - mediana) <= tolerancia) {
      float peso = max(1.0f, tempRobustaFiabilidad[i]);
      sumaT += (double)tempRobustaBuffer[i] * peso;
      sumaA += (double)tempRobustaAmbiente[i] * peso;
      sumaP += peso;
      sumaF += tempRobustaFiabilidad[i];
      usados++;
    }
  }
  if (usados <= 0 || sumaP <= 0.0) return false;
  temperatura = (float)(sumaT / sumaP);
  ambiente = (float)(sumaA / sumaP);
  fiabilidad = (float)(sumaF / (double)usados);
  return temperatura >= TEMP_MIN_APROX && temperatura <= TEMP_MAX_APROX;
}

bool temperatura_medicionSuficientementeEstable() {
  float t = 0, a = 0, f = 0;
  bool ok = temperatura_calcularRobusta(t, a, f);
  return ok && tempRobustaCount >= 2 && tempRobustaDispersion <= 0.35f && f >= 35.0f;
}

void temperatura_aplicarResultadoRobusto() {
  float t = 0, a = 0, f = 0;
  if (!temperatura_calcularRobusta(t, a, f)) return;
  tempFinal = t;
  tempAmbienteFinal = a;
  fiabilidadFinal = f;
  tempFinalDisponible = true;
  medicionFinalizadaWeb = true;
}

void temperatura_tomarLecturaDuranteExtension() {
  Serial.println("Tomando lectura adicional de temperatura...");
  ResultadoTemperatura lectura = leerTemperaturaFiltrada();
  if (lectura.calidad == LECTURA_MALA) {
    estadoTemperaturaWeb = "Lectura adicional no confiable.";
    mensajeTemperaturaWeb = "Mantenga la frente inmovil y a la misma distancia.";
    return;
  }

  totalLecturasTemperaturaValidas++;
  contadorLecturasWeb = totalLecturasTemperaturaValidas;
  tempActualDisponible = true;
  tempActual = lectura.tempCorporal;
  fiabilidadActual = lectura.fiabilidad;
  estadoTemperaturaWeb = obtenerEstadoTemperatura(lectura.tempCorporal);
  mensajeTemperaturaWeb = "Lectura adicional registrada; se esta consolidando la mediana.";
  temperatura_guardarMuestraRobusta(lectura);

  if (lectura.fiabilidad > mayorFiabilidadTemperatura) {
    mayorFiabilidadTemperatura = lectura.fiabilidad;
    mejorLecturaTemperatura = lectura;
  }
}

void temperatura_forzarRespaldoFinal() {
  if (tempFinalDisponible) return;

  // 1) Intentar recuperar el bus una ultima vez, pero NO descartar las muestras
  // fisicas ya obtenidas durante la etapa si la reconexion final falla.
  if (!mlxDetectado) {
    Serial.println("Respaldo temperatura: intentando una ultima reconexion del MLX90614.");
    if (mlx.begin(0x5A, &Wire)) {
      mlxDetectado = true;
      for (int i = 0; i < 3; i++) {
        float obj = mlx.readObjectTempC();
        float amb = mlx.readAmbientTempC();
        temperatura_guardarFisica(obj + OFFSET_CALIBRACION, amb);
        delay(120);
      }
    } else {
      Serial.println("MLX90614 no reconecto; se revisaran las muestras fisicas ya capturadas.");
    }
  }

  // 2) Si el sensor responde, tomar un lote final corto. Estas lecturas se
  // guardan aunque la diferencia objeto-ambiente o la dispersion sean malas.
  if (mlxDetectado) {
    for (int i = 0; i < 15; i++) {
      float obj = mlx.readObjectTempC();
      float amb = mlx.readAmbientTempC();
      temperatura_guardarFisica(obj + OFFSET_CALIBRACION, amb);
      delay(40);
    }
  }

  // 3) Publicar la mediana de las lecturas REALES disponibles como respaldo.
  // Puede estar fuera del rango clinico principal si la frente estuvo lejos;
  // por eso queda marcada como baja confianza y no debe decidir el triaje.
  float objetoFisico = 0.0f;
  float ambienteFisico = 0.0f;
  if (temperatura_obtenerFisicaMediana(objetoFisico, ambienteFisico)) {
    tempFinal = objetoFisico;
    tempAmbienteFinal = ambienteFisico;
    fiabilidadFinal = 3.0f;
    tempFinalDisponible = true;
    medicionFinalizadaWeb = true;
    temperaturaValorRespaldoForzado = true;
    estadoTemperaturaWeb = "Lectura de respaldo: " + obtenerEstadoTemperatura(tempFinal);
    mensajeTemperaturaWeb =
      "Valor numerico tomado de muestras fisicas reales del MLX90614; baja confianza por distancia/movimiento.";
    Serial.print("Temperatura publicada desde muestras fisicas de respaldo: ");
    Serial.print(tempFinal, 2);
    Serial.println(" C");
    return;
  }

  // 4) Si no hubo ni una sola lectura fisica finita, no se fabrica un numero.
  tempFinalDisponible = false;
  medicionFinalizadaWeb = true;
  fiabilidadFinal = 0.0f;
  estadoTemperaturaWeb = "MLX90614 sin lectura fisica.";
  mensajeTemperaturaWeb = "No se puede generar una temperatura real si el sensor no entrega datos.";
  Serial.println("Temperatura sin valor: no existio ninguna lectura fisica util del MLX90614.");
}

void ordenar(float datos[], int n) {
  for (int i = 0; i < n - 1; i++) {
    for (int j = i + 1; j < n; j++) {
      if (datos[j] < datos[i]) {
        float temp = datos[i];
        datos[i] = datos[j];
        datos[j] = temp;
      }
    }
  }
}

float limitar(float valor, float minimo, float maximo) {
  if (valor < minimo) return minimo;
  if (valor > maximo) return maximo;
  return valor;
}

float calcularFiabilidad(int muestrasValidas, float rangoMuestras, float diferenciaAmbiente) {
  float factorEstabilidad = 1.0f - (rangoMuestras / RANGO_MAX_APROX);
  factorEstabilidad = limitar(factorEstabilidad, 0.0f, 1.0f);

  float factorMuestras = (float)muestrasValidas / (float)NUM_MUESTRAS;
  factorMuestras = limitar(factorMuestras, 0.0f, 1.0f);

  float factorPresencia = (diferenciaAmbiente - DELTA_MIN_MALA) / (DELTA_IDEAL - DELTA_MIN_MALA);
  factorPresencia = limitar(factorPresencia, 0.0f, 1.0f);

  float fiabilidad = (factorEstabilidad * 0.50f) +
                     (factorMuestras * 0.30f) +
                     (factorPresencia * 0.20f);

  return fiabilidad * 100.0f;
}

ResultadoTemperatura leerTemperaturaFiltrada() {
  float lecturasObjeto[NUM_MUESTRAS];
  float lecturasAmbiente[NUM_MUESTRAS];
  int muestrasValidas = 0;

  for (int i = 0; i < NUM_MUESTRAS; i++) {
    float obj = mlx.readObjectTempC();
    float amb = mlx.readAmbientTempC();

    // Guardar toda lectura fisica util antes de aplicar los criterios estrictos.
    temperatura_guardarFisica(obj + OFFSET_CALIBRACION, amb);

    if (!isnan(obj) && !isnan(amb) &&
        obj > -10.0f && obj < 80.0f &&
        amb > -10.0f && amb < 80.0f) {
      lecturasObjeto[muestrasValidas] = obj;
      lecturasAmbiente[muestrasValidas] = amb;
      muestrasValidas++;
    }

    delay(DELAY_MUESTRA_MS);
  }

  ResultadoTemperatura resultado;

  if (muestrasValidas < MIN_MUESTRAS_VALIDAS) {
    resultado.tempAmbiente = 0;
    resultado.tempCorporal = 0;
    resultado.rangoMuestras = 0;
    resultado.diferenciaAmbiente = 0;
    resultado.fiabilidad = 0;
    resultado.calidad = LECTURA_MALA;
    return resultado;
  }

  ordenar(lecturasObjeto, muestrasValidas);
  ordenar(lecturasAmbiente, muestrasValidas);

  int inicio = muestrasValidas * 0.20f;
  int fin = muestrasValidas - inicio;

  float sumaObjeto = 0;
  float sumaAmbiente = 0;
  int contador = 0;

  for (int i = inicio; i < fin; i++) {
    sumaObjeto += lecturasObjeto[i];
    sumaAmbiente += lecturasAmbiente[i];
    contador++;
  }

  float tempObjeto = (sumaObjeto / contador) + OFFSET_CALIBRACION;
  float tempAmbiente = sumaAmbiente / contador;
  float rangoMuestras = lecturasObjeto[fin - 1] - lecturasObjeto[inicio];
  float diferenciaAmbiente = tempObjeto - tempAmbiente;
  float fiabilidad = calcularFiabilidad(muestrasValidas, rangoMuestras, diferenciaAmbiente);

  CalidadLectura calidad = LECTURA_APROXIMADA;

  if (isnan(tempObjeto) || isnan(tempAmbiente)) {
    calidad = LECTURA_MALA;
    fiabilidad = 0;
  } else if (tempObjeto < TEMP_MIN_APROX || tempObjeto > TEMP_MAX_APROX) {
    calidad = LECTURA_MALA;
    fiabilidad = 0;
  } else if (diferenciaAmbiente < DELTA_MIN_MALA) {
    calidad = LECTURA_MALA;
    fiabilidad = 0;
  } else if (rangoMuestras > RANGO_MAX_APROX) {
    calidad = LECTURA_MALA;
    fiabilidad = 0;
  }

  resultado.tempAmbiente = tempAmbiente;
  resultado.tempCorporal = tempObjeto;
  resultado.rangoMuestras = rangoMuestras;
  resultado.diferenciaAmbiente = diferenciaAmbiente;
  resultado.fiabilidad = fiabilidad;
  resultado.calidad = calidad;
  return resultado;
}

void mostrarEstadoTemperatura(float tempCorporal) {
  if (tempCorporal >= 29.0f && tempCorporal < 32.0f) Serial.println("Estado: Lectura baja. Puede estar lejos de la frente.");
  else if (tempCorporal >= 32.0f && tempCorporal < 37.5f) Serial.println("Estado: Temperatura dentro de rango normal.");
  else if (tempCorporal >= 37.5f && tempCorporal < 38.5f) Serial.println("Estado: Posible temperatura elevada.");
  else if (tempCorporal >= 38.5f && tempCorporal <= 42.0f) Serial.println("Estado: Posible fiebre.");
  else if (tempCorporal > 42.0f && tempCorporal <= 46.0f) Serial.println("Estado: Lectura alta. Verifique la posicion del sensor.");
  else Serial.println("Estado: Lectura fuera de rango.");
}

String obtenerEstadoTemperatura(float tempCorporal) {
  if (tempCorporal >= 29.0f && tempCorporal < 32.0f) return "Lectura baja. Puede estar lejos de la frente.";
  if (tempCorporal >= 32.0f && tempCorporal < 37.5f) return "Temperatura dentro de rango normal.";
  if (tempCorporal >= 37.5f && tempCorporal < 38.5f) return "Posible temperatura elevada.";
  if (tempCorporal >= 38.5f && tempCorporal <= 42.0f) return "Posible fiebre.";
  if (tempCorporal > 42.0f && tempCorporal <= 46.0f) return "Lectura alta. Verifique la posicion del sensor.";
  return "Lectura fuera de rango.";
}

void iniciarEtapaTemperatura() {
  etapa = ETAPA_TEMPERATURA;
  temperaturaCongelada = false;
  inicioEtapaTemperatura = millis();
  ultimaMedicionTemperatura = 0;
  primeraMedicionTemperatura = true;
  mayorFiabilidadTemperatura = -1.0f;
  totalLecturasTemperaturaValidas = 0;
  contadorLecturasWeb = 0;
  tempActualDisponible = false;
  tempFinalDisponible = false;
  medicionFinalizadaWeb = false;
  tempActual = 0.0f;
  fiabilidadActual = 0.0f;
  tempFinal = 0.0f;
  fiabilidadFinal = 0.0f;
  tempAmbienteFinal = 0.0f;
  estadoTemperaturaWeb = "Esperando lectura valida";
  mensajeTemperaturaWeb = "Acerque la frente al MLX90614 y mantengala estable durante 20 segundos.";
  extensionTemperaturaEvaluada = false;
  extensionTemperaturaActiva = false;
  temperaturaValorRespaldoForzado = false;
  temperatura_resetRobusta();
  temperatura_resetFisica();

  // Primera lectura instantanea para la tarjeta web. No usa un valor fijo:
  // procede directamente del MLX90614 y solo se muestra durante esta etapa.
  if (mlxDetectado) {
    float objInicial = mlx.readObjectTempC();
    float ambInicial = mlx.readAmbientTempC();
    temperatura_guardarFisica(objInicial + OFFSET_CALIBRACION, ambInicial);
  }

  Serial.println();
  Serial.println("========== ETAPA TEMPERATURA ==========");
  Serial.println("Acerque la frente al MLX90614 durante 20 segundos.");
  Serial.println("=======================================");
}

void actualizarEtapaTemperatura() {
  if (etapa != ETAPA_TEMPERATURA) return;

  unsigned long ahora = millis();
  unsigned long transcurrido = ahora - inicioEtapaTemperatura;

  if (!mlxDetectado) {
    static unsigned long ultimoIntentoMLX = 0;
    estadoTemperaturaWeb = "Error: MLX90614 no detectado.";
    mensajeTemperaturaWeb = "Revise SDA 21, SCL 22, VCC y GND.";

    if (ahora - ultimoIntentoMLX >= 5000UL) {
      ultimoIntentoMLX = ahora;
      Serial.println("Intentando detectar nuevamente el MLX90614...");
      if (mlx.begin(0x5A, &Wire)) {
        mlxDetectado = true;
        Serial.println("MLX90614 detectado correctamente.");
        for (int i = 0; i < 5; i++) {
          mlx.readObjectTempC();
          mlx.readAmbientTempC();
          delay(200);
        }
      }
    }
  }

  if (mlxDetectado &&
      (primeraMedicionTemperatura || ahora - ultimaMedicionTemperatura >= INTERVALO_MEDICION_MS) &&
      transcurrido < TIEMPO_TEMPERATURA_ETAPA_MS) {
    primeraMedicionTemperatura = false;
    ultimaMedicionTemperatura = ahora;

    Serial.println("Tomando lectura filtrada de temperatura...");
    mensajeTemperaturaWeb = "Tomando lectura. Mantenga la frente cerca del sensor.";

    ResultadoTemperatura lectura = leerTemperaturaFiltrada();

    if (lectura.calidad == LECTURA_MALA) {
      Serial.println("Lectura no confiable. Esta lectura no sera contada.");
      estadoTemperaturaWeb = "Lectura no confiable.";
      mensajeTemperaturaWeb = "Acerque correctamente la frente y evite movimientos.";
    } else {
      totalLecturasTemperaturaValidas++;
      temperatura_guardarMuestraRobusta(lectura);
      contadorLecturasWeb = totalLecturasTemperaturaValidas;
      tempActualDisponible = true;
      tempActual = lectura.tempCorporal;
      fiabilidadActual = lectura.fiabilidad;
      estadoTemperaturaWeb = obtenerEstadoTemperatura(lectura.tempCorporal);
      mensajeTemperaturaWeb = "Lectura valida registrada. Mantenga la posicion hasta terminar.";

      Serial.print("Lectura valida ");
      Serial.print(totalLecturasTemperaturaValidas);
      Serial.print(" | Temperatura: ");
      Serial.print(lectura.tempCorporal, 2);
      Serial.print(" C | Fiabilidad: ");
      Serial.print(lectura.fiabilidad, 1);
      Serial.println(" %");

      if (lectura.fiabilidad > mayorFiabilidadTemperatura) {
        mayorFiabilidadTemperatura = lectura.fiabilidad;
        mejorLecturaTemperatura = lectura;
      }
    }
  }

  if (transcurrido >= TIEMPO_TEMPERATURA_ETAPA_MS && !extensionTemperaturaEvaluada) {
    extensionTemperaturaEvaluada = true;
    extensionTemperaturaActiva = !temperatura_medicionSuficientementeEstable();
    if (extensionTemperaturaActiva) {
      estadoTemperaturaWeb = "Estabilizacion adicional activada.";
      mensajeTemperaturaWeb = "Se agregaron 10 segundos para consolidar la temperatura.";
      Serial.println("Temperatura aun inestable. Se agregan 10 segundos.");
    }
  }

  if (extensionTemperaturaActiva &&
      transcurrido >= TIEMPO_TEMPERATURA_ETAPA_MS &&
      transcurrido < TIEMPO_TEMPERATURA_ETAPA_MS + TIEMPO_EXTENSION_ESTABILIDAD_MS &&
      mlxDetectado && ahora - ultimaMedicionTemperatura >= INTERVALO_MEDICION_MS) {
    ultimaMedicionTemperatura = ahora;
    temperatura_tomarLecturaDuranteExtension();
  }

  if (extensionTemperaturaActiva &&
      transcurrido < TIEMPO_TEMPERATURA_ETAPA_MS + TIEMPO_EXTENSION_ESTABILIDAD_MS) {
    return;
  }

  if (millis() - inicioEtapaTemperatura >= TIEMPO_TEMPERATURA_ETAPA_MS) {
    temperaturaCongelada = true;

    if (mayorFiabilidadTemperatura >= 0.0f && totalLecturasTemperaturaValidas > 0) {
      tempFinalDisponible = true;
      medicionFinalizadaWeb = true;
      tempFinal = mejorLecturaTemperatura.tempCorporal;
      fiabilidadFinal = mejorLecturaTemperatura.fiabilidad;
      tempAmbienteFinal = mejorLecturaTemperatura.tempAmbiente;
      temperatura_aplicarResultadoRobusto();
      estadoTemperaturaWeb = obtenerEstadoTemperatura(tempFinal);
      mensajeTemperaturaWeb = "Medicion de temperatura finalizada.";

      Serial.println("====================================");
      Serial.println(" RESULTADO FINAL DE TEMPERATURA");
      Serial.print("Temperatura corporal final: ");
      Serial.print(tempFinal, 2);
      Serial.println(" C");
      Serial.print("Fiabilidad final: ");
      Serial.print(fiabilidadFinal, 1);
      Serial.println(" %");
      mostrarEstadoTemperatura(tempFinal);
      Serial.println("====================================");
    } else {
      tempFinalDisponible = false;
      estadoTemperaturaWeb = "No se obtuvo una lectura valida.";
      mensajeTemperaturaWeb = "La secuencia continuara; revise el sensor antes de una nueva medicion.";
      Serial.println("No se obtuvo una lectura valida de temperatura.");
    }

    // No se fuerza una temperatura final a partir del respaldo amplio. El
    // valor fisico provisional se usa solamente MIENTRAS se esta midiendo.
    // Si ninguna lectura supera los criterios normales, el resultado final
    // queda como no validado en lugar de repetir artificialmente un valor.

    iniciarEsperaEntreSenales(
      DESTINO_CARDIOVASCULAR,
      "Retire la frente del sensor. En unos segundos coloque el dedo en el MAX30102 y el sensor de pulso en el lobulo."
    );
  }
}

// =====================================================
//                    MAX30102 - SENSOR
// =====================================================
MAX30105 max30102;

// =====================================================
//              MAX30102 - CONFIGURACION GENERAL
// =====================================================
#define MAX_BUFFER_SIZE 100
#define MAX_RESULTADOS 30
#define MAX_ALGO_STEP 25

const float MAX_PLOT_FS = 28.0;
const unsigned long MAX_PLOT_TS_US = (unsigned long)(1000000.0 / MAX_PLOT_FS);

const uint32_t MAX_FINGER_THRESHOLD_BASE = 18000;
const uint32_t MAX_FINGER_THRESHOLD_RELEASE = 13000;
const uint32_t MAX_IR_SAT_LIMIT = 245000;

const uint32_t MAX_IR_TARGET_LOW_BASE = 70000;
const uint32_t MAX_IR_TARGET_HIGH_BASE = 190000;
const uint32_t MAX_IR_MIN_QUALITY_BASE = 30000;
const uint32_t MAX_IR_MAX_QUALITY_BASE = 238000;
const float MAX_AC_MIN_QUALITY_BASE = 4.0;

const unsigned long MAX_STABILIZE_TIME_MS = 1800;
const unsigned long MAX_TOTAL_WAIT_MS = 20000;

const float MAX_DC_ALPHA = 0.995;
const float MAX_RAW_ALPHA = 0.22;
const float MAX_LP_FAST_ALPHA = 0.18;
const float MAX_LP_SLOW_ALPHA = 0.014;
const float MAX_PPG_SMOOTH_ALPHA = 0.24;

const byte MAX_LED_TECHO_TERMICO = 180; // evita mantener el LED cerca del maximo durante periodos largos
byte max_ledBrightness = 58;
const byte max_sampleAverage = 4;
const byte max_ledMode = 2;
const int max_sampleRate = 100;
const int max_pulseWidth = 411;
const int max_adcRange = 16384;

uint32_t max_irBuffer[MAX_BUFFER_SIZE];
uint32_t max_redBuffer[MAX_BUFFER_SIZE];
uint32_t max_irOrdenado[MAX_BUFFER_SIZE];
uint32_t max_redOrdenado[MAX_BUFFER_SIZE];

int max_bufferIndex = 0;
int max_samplesInBuffer = 0;
int max_samplesSinceAlgorithm = 0;

int32_t max_spo2Alg = 0;
int8_t max_validSPO2 = 0;
int32_t max_heartRateAlg = 0;
int8_t max_validHeartRate = 0;

bool max_sensorInicializado = false;

uint32_t max_rawIR = 0;
uint32_t max_rawRED = 0;

float max_rawSmooth = 0;
float max_dcLevel = 0;
float max_acSignal = 0;
float max_lpFast = 0;
float max_lpSlow = 0;
float max_ppgFiltered = 0;
float max_bpmFiltered = 0;
float max_acLevel = 0;

bool max_fingerPresent = false;
bool max_previousFingerPresent = false;
int max_fingerScore = 0;

bool max_sensorSaturado = false;
bool max_estabilizando = false;
unsigned long max_fingerDetectedTime = 0;

enum MaxPerfilOptico : uint8_t {
  MAX_PERFIL_CLARO = 0,
  MAX_PERFIL_MEDIO = 1,
  MAX_PERFIL_MORENO = 2,
  MAX_PERFIL_ALTA_ABSORCION = 3
};

MaxPerfilOptico max_perfilOptico = MAX_PERFIL_MEDIO;

uint32_t max_fingerThresholdActual = MAX_FINGER_THRESHOLD_BASE;
uint32_t max_irTargetLowActual = MAX_IR_TARGET_LOW_BASE;
uint32_t max_irTargetHighActual = MAX_IR_TARGET_HIGH_BASE;
uint32_t max_irMinQualityActual = MAX_IR_MIN_QUALITY_BASE;
uint32_t max_irMaxQualityActual = MAX_IR_MAX_QUALITY_BASE;
float max_acMinQualityActual = MAX_AC_MIN_QUALITY_BASE;
byte max_ledMinActual = 6;
byte max_ledMaxActual = 180;
byte max_ledStepActual = 3;

float max_bpm = 0;
bool max_bpmValido = false;
bool max_bpmListo = false;

float max_bpmFinal = 0;
float max_bpmGraficaActual = 75.0;
float max_lastGoodBPM = 0;
unsigned long max_lastGoodBPMTime = 0;

float max_noiseLevel = 2.5;
float max_peakLevel = 25.0;
float max_thresholdPulse = 8.0;

bool max_inPeak = false;
float max_candidatePeak = 0;
unsigned long max_candidatePeakTime = 0;
unsigned long max_lastAcceptedPeakTime = 0;
unsigned long max_candidatePeakTimeUs = 0;
unsigned long max_lastAcceptedPeakTimeUs = 0;

float max_posLevel = 5.0;
float max_negLevel = 5.0;

#define MAX_BPM_AVG_N 12
// Rango usado para evitar dobles conteos por picos secundarios en reposo.
// El sensor sigue mostrando BPM normal, pero rechaza lecturas altas falsas.
float max_bpmBuffer[MAX_BPM_AVG_N];
int max_bpmIndex = 0;
int max_bpmCount = 0;

float max_resultadosHR[MAX_RESULTADOS];
float max_resultadosSpO2[MAX_RESULTADOS];
float max_resultadosBPMInterno[MAX_RESULTADOS];

int max_totalHR = 0;
int max_totalSpO2 = 0;
int max_totalBPMInterno = 0;

bool max_medicionCongelada = false;
unsigned long max_tiempoCongelado = 0;
float max_bpmCongelado = 0;
float max_spo2Congelado = 0;
bool max_bpmCongeladoValido = false;
bool max_spo2CongeladoValido = false;

float max_bpmAlgPromedio = 0;
float max_spo2Final = 0;
bool max_spo2Listo = false;

float max_ecgPhase = 0.0;
bool max_graphActive = false;
bool max_previousGraphActive = false;


// =====================================================
//   CONTROL ROBUSTO DE CALIDAD Y ESTABILIDAD PARA SpO2
// =====================================================
// El algoritmo Maxim/SparkFun original permanece intacto. Este bloque
// evita mezclar ventanas tomadas con distintas corrientes LED, evalua la
// coherencia entre RED e IR y consolida el resultado mediante mediana/MAD.
#define MAX_SPO2_ROBUST_N 24
const float MAX_SPO2_MIN_TECNICO = 70.0f;
const float MAX_SPO2_MAX_TECNICO = 100.0f;
const unsigned long MAX_LED_SETTLE_SPO2_MS = 1100UL;
const unsigned long MAX_SPO2_STORE_INTERVAL_MS = 500UL;

float max_spo2RobustBuffer[MAX_SPO2_ROBUST_N];
float max_spo2QualityBuffer[MAX_SPO2_ROBUST_N];
int max_spo2RobustCount = 0;
int max_spo2RobustIndex = 0;
unsigned long max_ultimoCambioLEDSpO2 = 0;
unsigned long max_ultimoRegistroSpO2Robusto = 0;
float max_ultimoRatioRSpO2 = 0.0f;
float max_ultimaCorrelacionSpO2 = 0.0f;
float max_ultimoPIIrSpO2 = 0.0f;
float max_ultimoMovimientoSpO2 = 0.0f;
float max_ultimaCalidadSpO2 = 0.0f;

float max_clampSpO2(float valor, float minimo, float maximo) {
  if (valor < minimo) return minimo;
  if (valor > maximo) return maximo;
  return valor;
}

// Presentacion de SpO2 con una decimal.
// Se evita redondear prematuramente a entero porque en las pruebas varios
// valores diferentes terminaron mostrandose todos como 99 %.
float max_redondearSpO2MedioAbajo(float valor) {
  // REVISION 2026-08-24:
  // Se conserva 0.1 % de resolucion hasta el final. La version anterior
  // convertia prematuramente muchos resultados diferentes en 99 %.
  if (!isfinite(valor) || valor <= 0.0f) return 0.0f;
  float v = roundf(valor * 10.0f) / 10.0f;
  return max_clampSpO2(v, MAX_SPO2_MIN_TECNICO, MAX_SPO2_MAX_TECNICO);
}

// =====================================================
//       CALIBRACION AJUSTABLE DEL EXTREMO ALTO SpO2
// =====================================================
// Las 15 comparaciones mostraron tendencia a concentrar la salida en 99 %.
// Se comprime suavemente el extremo alto por encima de 97 % y se conserva
// una decimal. Este es un ajuste inicial del prototipo y debe revalidarse con
// nuevas mediciones simultaneas contra el pulsioximetro de referencia.
const float MAX_SPO2_CAL_PIVOT = 97.0f;
const float MAX_SPO2_CAL_HIGH_GAIN = 0.38f; // ajuste inicial con las 15 comparaciones realizadas
const float MAX_SPO2_CAL_OFFSET = 0.25f; // corrige sesgo alto sin fijar un valor artificial

float max_calibrarSpO2ConReferencia(float valorCrudo) {
  if (!isfinite(valorCrudo) || valorCrudo <= 0.0f) return 0.0f;

  float calibrado = valorCrudo;
  if (calibrado > MAX_SPO2_CAL_PIVOT) {
    calibrado = MAX_SPO2_CAL_PIVOT +
                (calibrado - MAX_SPO2_CAL_PIVOT) * MAX_SPO2_CAL_HIGH_GAIN;
  }
  calibrado += MAX_SPO2_CAL_OFFSET;

  return max_clampSpO2(calibrado, MAX_SPO2_MIN_TECNICO, MAX_SPO2_MAX_TECNICO);
}

void max_resetSpO2Robusto() {
  max_spo2RobustCount = 0;
  max_spo2RobustIndex = 0;
  max_ultimoRegistroSpO2Robusto = 0;
  max_ultimoRatioRSpO2 = 0.0f;
  max_ultimaCorrelacionSpO2 = 0.0f;
  max_ultimoPIIrSpO2 = 0.0f;
  max_ultimoMovimientoSpO2 = 0.0f;
  max_ultimaCalidadSpO2 = 0.0f;
  max_ultimoCambioLEDSpO2 = millis();
  for (int i = 0; i < MAX_SPO2_ROBUST_N; i++) {
    max_spo2RobustBuffer[i] = 0.0f;
    max_spo2QualityBuffer[i] = 0.0f;
  }
}

void max_marcarCambioLEDSpO2() {
  max_ultimoCambioLEDSpO2 = millis();

  // Una variacion de corriente cambia el nivel DC de RED e IR. Se vacia
  // solamente la ventana cruda para no mezclar dos condiciones opticas.
  max_bufferIndex = 0;
  max_samplesInBuffer = 0;
  max_samplesSinceAlgorithm = 0;
  max30102.clearFIFO();
}

void max_ordenarSpO2Local(float datos[], int n) {
  for (int i = 0; i < n - 1; i++) {
    for (int j = i + 1; j < n; j++) {
      if (datos[j] < datos[i]) {
        float temporal = datos[i];
        datos[i] = datos[j];
        datos[j] = temporal;
      }
    }
  }
}

float max_medianaSpO2Local(float datos[], int n) {
  if (n <= 0) return 0.0f;
  float copia[MAX_SPO2_ROBUST_N];
  for (int i = 0; i < n; i++) copia[i] = datos[i];
  max_ordenarSpO2Local(copia, n);
  if ((n % 2) == 0) return 0.5f * (copia[n / 2 - 1] + copia[n / 2]);
  return copia[n / 2];
}

bool max_evaluarVentanaSpO2Robusta(
  uint32_t red[], uint32_t ir[], int n,
  float &spo2PorRatio, float &calidadVentana
) {
  spo2PorRatio = 0.0f;
  calidadVentana = 0.0f;

  if (n < 50) return false;
  if (!max_fingerPresent || max_sensorSaturado || max_estabilizando) return false;
  if (millis() - max_ultimoCambioLEDSpO2 < MAX_LED_SETTLE_SPO2_MS) return false;

  double mediaRed = 0.0;
  double mediaIr = 0.0;
  for (int i = 0; i < n; i++) {
    mediaRed += (double)red[i];
    mediaIr += (double)ir[i];
  }
  mediaRed /= (double)n;
  mediaIr /= (double)n;

  if (mediaRed <= 1000.0 || mediaIr <= 1000.0) return false;
  if (mediaIr < (double)max_irMinQualityActual || mediaIr > (double)max_irMaxQualityActual) return false;

  // Regresion lineal para quitar lentamente inclinaciones producidas por
  // presion del dedo o cambios de contacto dentro de la ventana.
  double centro = 0.5 * (double)(n - 1);
  double sumaTT = 0.0;
  double sumaTRed = 0.0;
  double sumaTIr = 0.0;
  for (int i = 0; i < n; i++) {
    double t = (double)i - centro;
    sumaTT += t * t;
    sumaTRed += t * ((double)red[i] - mediaRed);
    sumaTIr += t * ((double)ir[i] - mediaIr);
  }

  if (sumaTT <= 0.0) return false;
  double pendienteRed = sumaTRed / sumaTT;
  double pendienteIr = sumaTIr / sumaTT;

  double energiaRed = 0.0;
  double energiaIr = 0.0;
  double energiaCruzada = 0.0;
  double energiaDiferencias = 0.0;
  double residualIrAnterior = 0.0;

  for (int i = 0; i < n; i++) {
    double t = (double)i - centro;
    double residualRed = (double)red[i] - (mediaRed + pendienteRed * t);
    double residualIr = (double)ir[i] - (mediaIr + pendienteIr * t);

    energiaRed += residualRed * residualRed;
    energiaIr += residualIr * residualIr;
    energiaCruzada += residualRed * residualIr;

    if (i > 0) {
      double diferencia = residualIr - residualIrAnterior;
      energiaDiferencias += diferencia * diferencia;
    }
    residualIrAnterior = residualIr;
  }

  if (energiaRed <= 1.0 || energiaIr <= 1.0) return false;

  double rmsRed = sqrt(energiaRed / (double)n);
  double rmsIr = sqrt(energiaIr / (double)n);
  double correlacion = energiaCruzada / sqrt(energiaRed * energiaIr);
  double indiceMovimiento = sqrt(energiaDiferencias / (energiaIr + 1.0));
  double piIr = 100.0 * rmsIr / mediaIr;
  double piRed = 100.0 * rmsRed / mediaRed;

  if (rmsRed <= 0.0 || rmsIr <= 0.0 || piIr <= 0.0 || piRed <= 0.0) return false;

  double ratioR = (rmsRed / mediaRed) / (rmsIr / mediaIr);
  double spo2Estimado = -45.060 * ratioR * ratioR + 30.354 * ratioR + 94.845;

  max_ultimoRatioRSpO2 = (float)ratioR;
  max_ultimaCorrelacionSpO2 = (float)correlacion;
  max_ultimoPIIrSpO2 = (float)piIr;
  max_ultimoMovimientoSpO2 = (float)indiceMovimiento;

  float factorCorrelacion = max_clampSpO2(((float)correlacion - 0.35f) / 0.55f, 0.0f, 1.0f);
  float factorPI = 1.0f;
  if (piIr < 0.03) factorPI = max_clampSpO2((float)piIr / 0.03f, 0.0f, 1.0f);
  else if (piIr > 3.0) factorPI = max_clampSpO2((5.0f - (float)piIr) / 2.0f, 0.0f, 1.0f);
  float factorMovimiento = max_clampSpO2((1.85f - (float)indiceMovimiento) / 1.45f, 0.0f, 1.0f);
  float factorRatio = 1.0f;
  if (ratioR < 0.30) factorRatio = max_clampSpO2(((float)ratioR - 0.18f) / 0.12f, 0.0f, 1.0f);
  else if (ratioR > 1.35) factorRatio = max_clampSpO2((1.75f - (float)ratioR) / 0.40f, 0.0f, 1.0f);

  calidadVentana = 0.38f * factorCorrelacion +
                   0.25f * factorPI +
                   0.22f * factorMovimiento +
                   0.15f * factorRatio;
  max_ultimaCalidadSpO2 = calidadVentana;

  bool ventanaValida =
    correlacion >= 0.52 &&
    piIr >= 0.020 && piIr <= 4.0 &&
    ratioR >= 0.22 && ratioR <= 1.60 &&
    indiceMovimiento <= 1.70 &&
    spo2Estimado >= (double)MAX_SPO2_MIN_TECNICO &&
    spo2Estimado <= 101.0 &&
    calidadVentana >= 0.54f;

  if (!ventanaValida) return false;
  spo2PorRatio = max_clampSpO2((float)spo2Estimado, MAX_SPO2_MIN_TECNICO, MAX_SPO2_MAX_TECNICO);
  return true;
}

void max_agregarSpO2Robusta(float spo2, float calidad) {
  spo2 = max_calibrarSpO2ConReferencia(spo2);
  if (spo2 < MAX_SPO2_MIN_TECNICO || spo2 > MAX_SPO2_MAX_TECNICO) return;
  if (calidad < 0.54f) return;
  if (millis() - max_ultimoRegistroSpO2Robusto < MAX_SPO2_STORE_INTERVAL_MS) return;
  max_ultimoRegistroSpO2Robusto = millis();

  max_spo2RobustBuffer[max_spo2RobustIndex] = spo2;
  max_spo2QualityBuffer[max_spo2RobustIndex] = calidad;
  max_spo2RobustIndex++;
  if (max_spo2RobustIndex >= MAX_SPO2_ROBUST_N) max_spo2RobustIndex = 0;
  if (max_spo2RobustCount < MAX_SPO2_ROBUST_N) max_spo2RobustCount++;
}

float max_calcularSpO2RobustaFinal(bool &ok, float &dispersion) {
  ok = false;
  dispersion = 999.0f;
  if (max_spo2RobustCount < 5) return 0.0f;

  float valores[MAX_SPO2_ROBUST_N];
  float calidades[MAX_SPO2_ROBUST_N];
  for (int i = 0; i < max_spo2RobustCount; i++) {
    valores[i] = max_spo2RobustBuffer[i];
    calidades[i] = max_spo2QualityBuffer[i];
  }

  float mediana = max_medianaSpO2Local(valores, max_spo2RobustCount);
  float desviaciones[MAX_SPO2_ROBUST_N];
  for (int i = 0; i < max_spo2RobustCount; i++) desviaciones[i] = fabsf(valores[i] - mediana);
  float mad = max_medianaSpO2Local(desviaciones, max_spo2RobustCount);
  float tolerancia = 0.90f;
  if (3.0f * mad > tolerancia) tolerancia = 3.0f * mad;
  if (tolerancia > 2.50f) tolerancia = 2.50f;

  double sumaPonderada = 0.0;
  double sumaPesos = 0.0;
  double sumaCuadrados = 0.0;
  int usados = 0;

  for (int i = 0; i < max_spo2RobustCount; i++) {
    if (fabsf(valores[i] - mediana) <= tolerancia) {
      float peso = max_clampSpO2(calidades[i], 0.25f, 1.0f);
      sumaPonderada += (double)valores[i] * (double)peso;
      sumaPesos += (double)peso;
      usados++;
    }
  }

  if (usados < 5 || sumaPesos <= 0.0) return 0.0f;
  float promedio = (float)(sumaPonderada / sumaPesos);

  for (int i = 0; i < max_spo2RobustCount; i++) {
    if (fabsf(valores[i] - mediana) <= tolerancia) {
      float d = valores[i] - promedio;
      sumaCuadrados += (double)d * (double)d;
    }
  }

  dispersion = sqrtf((float)(sumaCuadrados / (double)usados));
  if (promedio < MAX_SPO2_MIN_TECNICO || promedio > MAX_SPO2_MAX_TECNICO) return 0.0f;
  if (dispersion > 1.8f) return 0.0f;

  ok = true;
  return promedio;
}

void max_procesarVentanaSpO2Robusta() {
  float spo2Ratio = 0.0f;
  float calidad = 0.0f;
  if (!max_evaluarVentanaSpO2Robusta(
        max_redOrdenado, max_irOrdenado, MAX_BUFFER_SIZE,
        spo2Ratio, calidad)) return;

  // El estimador por ratio conserva decimales. Maxim entrega un entero y
  // por eso se usa como confirmacion, no como estimador dominante.
  float candidato = spo2Ratio;

  if (max_validSPO2 &&
      max_spo2Alg >= (int32_t)MAX_SPO2_MIN_TECNICO &&
      max_spo2Alg <= 100) {

    float diferencia = fabsf((float)max_spo2Alg - spo2Ratio);

    if (diferencia <= 2.0f) {
      candidato = 0.30f * (float)max_spo2Alg + 0.70f * spo2Ratio;
    } else if (diferencia <= 3.5f && calidad >= 0.78f) {
      candidato = spo2Ratio;
    } else {
      // RED/IR y Maxim se contradicen demasiado: la ventana se descarta.
      return;
    }
  }

  max_agregarSpO2Robusta(candidato, calidad);
}

void max_aplicarSpO2RobustaActual() {
  bool ok = false;
  float dispersion = 999.0f;
  float valor = max_calcularSpO2RobustaFinal(ok, dispersion);
  if (!ok) return;

  if (max_spo2Final <= 0.0f) max_spo2Final = valor;
  else max_spo2Final = 0.92f * max_spo2Final + 0.08f * valor;
  max_spo2Final = max_clampSpO2(max_spo2Final, MAX_SPO2_MIN_TECNICO, MAX_SPO2_MAX_TECNICO);
  max_spo2Listo = true;
}

// =====================================================
//       RESPALDO DE BPM DEL MAX30102 CON checkForBeat
// =====================================================
// El algoritmo original se conserva. Este respaldo utiliza la deteccion
// de latido incluida en heartRate.h y solo participa cuando existe dedo,
// la senal no esta saturada y ya termino el tiempo de estabilizacion.
#define MAX_FALLBACK_BPM_N 12
float max_bpmFallbackBuffer[MAX_FALLBACK_BPM_N];
int max_bpmFallbackCount = 0;
int max_bpmFallbackIndex = 0;
float max_bpmFallback = 0.0f;
bool max_bpmFallbackValido = false;
unsigned long max_ultimoLatidoFallback = 0;
unsigned long max_ultimoFallbackValido = 0;

void max_resetFallbackBPM() {
  max_bpmFallbackCount = 0;
  max_bpmFallbackIndex = 0;
  max_bpmFallback = 0.0f;
  max_bpmFallbackValido = false;
  max_ultimoLatidoFallback = 0;
  max_ultimoFallbackValido = 0;
  for (int i = 0; i < MAX_FALLBACK_BPM_N; i++) max_bpmFallbackBuffer[i] = 0.0f;
}

float max_promedioFallbackBPM() {
  if (max_bpmFallbackCount <= 0) return 0.0f;

  float copia[MAX_FALLBACK_BPM_N];
  for (int i = 0; i < max_bpmFallbackCount; i++) copia[i] = max_bpmFallbackBuffer[i];

  for (int i = 0; i < max_bpmFallbackCount - 1; i++) {
    for (int j = i + 1; j < max_bpmFallbackCount; j++) {
      if (copia[j] < copia[i]) {
        float temporal = copia[i];
        copia[i] = copia[j];
        copia[j] = temporal;
      }
    }
  }

  int inicio = (max_bpmFallbackCount >= 5) ? 1 : 0;
  int fin = (max_bpmFallbackCount >= 5) ? max_bpmFallbackCount - 1 : max_bpmFallbackCount;
  float suma = 0.0f;
  int cantidad = 0;

  for (int i = inicio; i < fin; i++) {
    suma += copia[i];
    cantidad++;
  }

  if (cantidad <= 0) return copia[max_bpmFallbackCount / 2];
  return suma / cantidad;
}

void max_procesarFallbackBeat(uint32_t ir) {
  if (!max_fingerPresent || max_sensorSaturado || max_estabilizando) return;
  if (ir < MAX_FINGER_THRESHOLD_RELEASE || max_acLevel < 2.0f) return;
  if (!checkForBeat((long)ir)) return;

  unsigned long ahora = millis();

  if (max_ultimoLatidoFallback > 0) {
    unsigned long ibi = ahora - max_ultimoLatidoFallback;

    // Refractario de 300 ms para el respaldo PPG: evita que checkForBeat
    // contabilice la onda dicrota como un segundo latido.
    if (ibi >= 300UL && ibi <= IBI_SENSOR_MAX_MS) {
      float bpmInstantaneo = 60000.0f / (float)ibi;
      bool aceptado = (bpmInstantaneo >= BPM_SENSOR_MIN && bpmInstantaneo <= BPM_SENSOR_MAX);

      if (aceptado && max_bpmFallbackCount >= 3) {
        float referencia = max_promedioFallbackBPM();
        float limite = max(12.0f, referencia * 0.18f);
        if (referencia >= BPM_SENSOR_MIN && referencia <= BPM_SENSOR_MAX &&
            fabsf(bpmInstantaneo - referencia) > limite) {
          aceptado = false;
        }
      }

      if (aceptado) {
        max_bpmFallbackBuffer[max_bpmFallbackIndex] = bpmInstantaneo;
        max_bpmFallbackIndex++;
        if (max_bpmFallbackIndex >= MAX_FALLBACK_BPM_N) max_bpmFallbackIndex = 0;
        if (max_bpmFallbackCount < MAX_FALLBACK_BPM_N) max_bpmFallbackCount++;

        max_bpmFallback = max_promedioFallbackBPM();
        max_bpmFallbackValido = (max_bpmFallbackCount >= 4 &&
                                 max_bpmFallback >= BPM_SENSOR_MIN &&
                                 max_bpmFallback <= BPM_SENSOR_MAX);
        max_ultimoFallbackValido = ahora;
      }
    }
  }

  max_ultimoLatidoFallback = ahora;
}

float max_limitar(float valor, float minimo, float maximo) {
  if (valor < minimo) return minimo;
  if (valor > maximo) return maximo;
  return valor;
}

float max_maxf(float a, float b) {
  return (a > b) ? a : b;
}

const char* max_nombrePerfilOptico() {
  switch (max_perfilOptico) {
    case MAX_PERFIL_CLARO: return "Claro";
    case MAX_PERFIL_MEDIO: return "Medio";
    case MAX_PERFIL_MORENO: return "Moreno";
    case MAX_PERFIL_ALTA_ABSORCION: return "Alta absorcion";
    default: return "Adaptativo";
  }
}

void max_aplicarLED() {
  // Proteccion termica: nunca se permite superar el techo definido.
  if (max_ledBrightness > MAX_LED_TECHO_TERMICO) {
    max_ledBrightness = MAX_LED_TECHO_TERMICO;
  }

  max30102.setPulseAmplitudeRed(max_ledBrightness);
  max30102.setPulseAmplitudeIR(max_ledBrightness);
  max30102.setPulseAmplitudeGreen(0);
  max_marcarCambioLEDSpO2();
}

void max_apagarLEDsReposo() {
  if (!max_sensorInicializado) return;

  // Se conserva la configuracion del sensor, pero se elimina la principal
  // fuente de calentamiento del modulo cuando ya no se esta midiendo.
  max30102.setPulseAmplitudeRed(0);
  max30102.setPulseAmplitudeIR(0);
  max30102.setPulseAmplitudeGreen(0);
}

void max_aplicarPerfilOptico() {
  switch (max_perfilOptico) {
    case MAX_PERFIL_CLARO:
      max_fingerThresholdActual = 20000;
      max_irTargetLowActual = 60000;
      max_irTargetHighActual = 155000;
      max_irMinQualityActual = 38000;
      max_irMaxQualityActual = 220000;
      max_acMinQualityActual = 6.5;
      max_ledMinActual = 6;
      max_ledMaxActual = 115;
      max_ledStepActual = 2;
      break;
    case MAX_PERFIL_MEDIO:
      max_fingerThresholdActual = 18000;
      max_irTargetLowActual = 70000;
      max_irTargetHighActual = 190000;
      max_irMinQualityActual = 32000;
      max_irMaxQualityActual = 232000;
      max_acMinQualityActual = 4.8;
      max_ledMinActual = 7;
      max_ledMaxActual = 170;
      max_ledStepActual = 3;
      break;
    case MAX_PERFIL_MORENO:
      max_fingerThresholdActual = 16000;
      max_irTargetLowActual = 82000;
      max_irTargetHighActual = 218000;
      max_irMinQualityActual = 26000;
      max_irMaxQualityActual = 238000;
      max_acMinQualityActual = 3.4;
      max_ledMinActual = 8;
      max_ledMaxActual = 225;
      max_ledStepActual = 4;
      break;
    case MAX_PERFIL_ALTA_ABSORCION:
      max_fingerThresholdActual = 14500;
      max_irTargetLowActual = 90000;
      max_irTargetHighActual = 232000;
      max_irMinQualityActual = 22000;
      max_irMaxQualityActual = 241000;
      max_acMinQualityActual = 2.8;
      max_ledMinActual = 10;
      max_ledMaxActual = 245;
      max_ledStepActual = 5;
      break;
  }

  // Aunque un perfil solicite 225 o 245, el modo termico limita el
  // valor maximo de corriente LED permitido.
  if (max_ledMaxActual > MAX_LED_TECHO_TERMICO) {
    max_ledMaxActual = MAX_LED_TECHO_TERMICO;
  }
}

void max_actualizarPerfilOptico() {
  if (!max_fingerPresent || max_sensorSaturado || max_rawIR < MAX_FINGER_THRESHOLD_RELEASE) return;

  float puntaje = 0.0;
  float ratioRedIR = 1.0;
  if (max_rawIR > 0) ratioRedIR = (float)max_rawRED / (float)max_rawIR;

  if (max_rawIR < 48000) puntaje += 2.6;
  else if (max_rawIR < 75000) puntaje += 1.6;
  else if (max_rawIR < 105000) puntaje += 0.7;
  else if (max_rawIR > 190000) puntaje -= 0.8;

  if (max_ledBrightness > 180) puntaje += 2.2;
  else if (max_ledBrightness > 130) puntaje += 1.4;
  else if (max_ledBrightness > 85) puntaje += 0.6;
  else if (max_ledBrightness < 35) puntaje -= 0.9;

  if (max_acLevel > 0 && max_acLevel < 3.2) puntaje += 1.1;
  else if (max_acLevel >= 3.2 && max_acLevel < 5.2) puntaje += 0.5;
  else if (max_acLevel > 20.0) puntaje -= 0.8;

  if (ratioRedIR > 1.20) puntaje += 0.5;
  else if (ratioRedIR < 0.72) puntaje -= 0.3;

  static float puntajeSuavizado = 1.0;
  puntajeSuavizado = 0.92 * puntajeSuavizado + 0.08 * puntaje;

  MaxPerfilOptico nuevoPerfil = MAX_PERFIL_MEDIO;
  if (puntajeSuavizado < 0.1) nuevoPerfil = MAX_PERFIL_CLARO;
  else if (puntajeSuavizado < 1.5) nuevoPerfil = MAX_PERFIL_MEDIO;
  else if (puntajeSuavizado < 3.3) nuevoPerfil = MAX_PERFIL_MORENO;
  else nuevoPerfil = MAX_PERFIL_ALTA_ABSORCION;

  static MaxPerfilOptico candidatoAnterior = MAX_PERFIL_MEDIO;
  static uint8_t repeticiones = 0;

  if (nuevoPerfil == candidatoAnterior) {
    if (repeticiones < 18) repeticiones++;
  } else {
    candidatoAnterior = nuevoPerfil;
    repeticiones = 0;
  }

  if (nuevoPerfil != max_perfilOptico && repeticiones >= 9) {
    max_perfilOptico = nuevoPerfil;
    max_aplicarPerfilOptico();
    if (max_ledBrightness < max_ledMinActual) max_ledBrightness = max_ledMinActual;
    if (max_ledBrightness > max_ledMaxActual) max_ledBrightness = max_ledMaxActual;
    max_aplicarLED();
  }
}

void max_ordenar(float datos[], int n) {
  for (int i = 0; i < n - 1; i++) {
    for (int j = i + 1; j < n; j++) {
      if (datos[j] < datos[i]) {
        float temp = datos[i]; datos[i] = datos[j]; datos[j] = temp;
      }
    }
  }
}

float max_promedioFiltrado(float datos[], int n, float tolerancia) {
  if (n <= 0) return 0;
  float copia[MAX_RESULTADOS];
  for (int i = 0; i < n; i++) copia[i] = datos[i];
  max_ordenar(copia, n);

  float mediana = (n % 2 == 0) ? (copia[n / 2 - 1] + copia[n / 2]) / 2.0 : copia[n / 2];

  float suma = 0;
  int cantidad = 0;
  for (int i = 0; i < n; i++) {
    if (fabs(datos[i] - mediana) <= tolerancia) {
      suma += datos[i];
      cantidad++;
    }
  }
  if (cantidad == 0) return mediana;
  return suma / cantidad;
}

void max_agregarResultado(float datos[], int &n, float valor) {
  if (datos == max_resultadosSpO2) valor = max_calibrarSpO2ConReferencia(valor);
  if (n < MAX_RESULTADOS) {
    datos[n++] = valor;
  } else {
    for (int i = 0; i < MAX_RESULTADOS - 1; i++) datos[i] = datos[i + 1];
    datos[MAX_RESULTADOS - 1] = valor;
  }
}

bool max_calidadSenalOK() {
  if (!max_fingerPresent) return false;
  if (max_sensorSaturado) return false;
  if (max_rawIR < max_irMinQualityActual) return false;
  if (max_rawIR > max_irMaxQualityActual) return false;
  if (max_acLevel < max_acMinQualityActual) return false;
  return true;
}

bool max_sensorConectado() {
  I2C_MAX.beginTransmission(0x57);
  return (I2C_MAX.endTransmission() == 0);
}

void max_ajustarLEDautomatico() {
  static unsigned long lastAdjust = 0;
  if (millis() - lastAdjust < 220) return;
  lastAdjust = millis();
  if (!max_fingerPresent) return;

  static unsigned long max_ultimoAjusteOpticoRobusto = 0;
  if (millis() - max_ultimoAjusteOpticoRobusto < 600UL) return;
  max_ultimoAjusteOpticoRobusto = millis();

  if (millis() - max_fingerDetectedTime >= 4500UL &&
      !max_sensorSaturado &&
      max_rawIR >= (uint32_t)((float)max_irTargetLowActual * 0.90f) &&
      max_rawIR <= (uint32_t)((float)max_irTargetHighActual * 1.05f) &&
      max_acLevel >= max_acMinQualityActual) {
    return;
  }

  max_actualizarPerfilOptico();
  bool cambio = false;

  if (max_sensorSaturado || max_rawIR > max_irTargetHighActual) {
    if (max_ledBrightness > max_ledMinActual + max_ledStepActual) max_ledBrightness -= max_ledStepActual;
    else max_ledBrightness = max_ledMinActual;
    cambio = true;
  } else if (max_rawIR < max_irTargetLowActual && max_rawIR > MAX_FINGER_THRESHOLD_RELEASE) {
    if (max_ledBrightness + max_ledStepActual < max_ledMaxActual) max_ledBrightness += max_ledStepActual;
    else max_ledBrightness = max_ledMaxActual;
    cambio = true;
  } else if (max_acLevel > 0 && max_acLevel < max_acMinQualityActual && max_rawIR < max_irMaxQualityActual && max_ledBrightness < max_ledMaxActual) {
    max_ledBrightness += 1;
    cambio = true;
  }

  if (cambio) {
    if (max_ledBrightness < max_ledMinActual) max_ledBrightness = max_ledMinActual;
    if (max_ledBrightness > max_ledMaxActual) max_ledBrightness = max_ledMaxActual;
    max_aplicarLED();
  }
}

bool max_iniciarSensor() {
  Serial.println("Buscando MAX30102...");

  if (!max30102.begin(I2C_MAX, I2C_SPEED_STANDARD)) {
    Serial.println("No se detecta el MAX30102. Revisa VCC, GND, SDA y SCL.");
    return false;
  }

  max30102.setup(max_ledBrightness, max_sampleAverage, max_ledMode, max_sampleRate, max_pulseWidth, max_adcRange);
  max_perfilOptico = MAX_PERFIL_MEDIO;
  max_aplicarPerfilOptico();
  max_aplicarLED();
  max30102.clearFIFO();

  max_rawSmooth = 50000;
  max_dcLevel = 50000;

  Serial.println("MAX30102 detectado correctamente.");
  Serial.print("LED inicial: "); Serial.println(max_ledBrightness);
  return true;
}

void max_resetBPM() {
  max_bpm = 0;
  max_bpmValido = false;
  max_bpmListo = false;
  max_noiseLevel = 2.5;
  max_peakLevel = 25.0;
  max_thresholdPulse = 8.0;
  max_inPeak = false;
  max_candidatePeak = 0;
  max_candidatePeakTime = 0;
  max_lastAcceptedPeakTime = 0;
  max_candidatePeakTimeUs = 0;
  max_lastAcceptedPeakTimeUs = 0;
  max_posLevel = 5.0;
  max_negLevel = 5.0;
  max_bpmIndex = 0;
  max_bpmCount = 0;
  for (int i = 0; i < MAX_BPM_AVG_N; i++) max_bpmBuffer[i] = 0;
  max_resetFallbackBPM();
}

void max_resetDatos() {
  max_bufferIndex = 0;
  max_samplesInBuffer = 0;
  max_samplesSinceAlgorithm = 0;
  max_totalHR = 0;
  max_totalSpO2 = 0;
  max_totalBPMInterno = 0;
  max_medicionCongelada = false;
  max_tiempoCongelado = 0;
  max_bpmCongelado = 0;
  max_spo2Congelado = 0;
  max_bpmCongeladoValido = false;
  max_spo2CongeladoValido = false;
  max_bpmAlgPromedio = 0;
  max_bpmFinal = 0;
  max_spo2Final = 0;
  max_bpmListo = false;
  max_spo2Listo = false;
  max_lastGoodBPM = 0;
  max_lastGoodBPMTime = 0;
  max_bpmGraficaActual = 75.0;
  max_ecgPhase = 0;
  extensionMAXEvaluada = false;
  extensionMAXActiva = false;
  maxBPMValorRespaldoForzado = false;
  maxSpO2ValorRespaldoForzado = false;
  max_resetAutocorrelacionExtendida();
  max_resetSpO2Robusto();
  for (int i = 0; i < MAX_BUFFER_SIZE; i++) {
    max_irBuffer[i] = 0;
    max_redBuffer[i] = 0;
  }
}

void max_resetFiltrosConValor(uint32_t ir) {
  max_rawSmooth = ir;
  max_dcLevel = ir;
  max_acSignal = 0;
  max_lpFast = 0;
  max_lpSlow = 0;
  max_ppgFiltered = 0;
  max_bpmFiltered = 0;
  max_acLevel = 0;
}

void max_actualizarEstadoDedo(uint32_t ir, uint32_t red) {
  max_sensorSaturado = (ir >= MAX_IR_SAT_LIMIT || red >= MAX_IR_SAT_LIMIT);

  uint32_t umbralEntrada = max_fingerThresholdActual;
  uint32_t umbralSalida = MAX_FINGER_THRESHOLD_RELEASE;

  bool posibleDedo = (!max_fingerPresent) ? (ir > umbralEntrada) : (ir > umbralSalida);

  if (posibleDedo && !max_sensorSaturado) max_fingerScore += (ir > umbralEntrada) ? 6 : 3;
  else max_fingerScore -= 8;

  if (max_fingerScore < 0) max_fingerScore = 0;
  if (max_fingerScore > 100) max_fingerScore = 100;

  max_fingerPresent = (max_fingerScore > 14);
}

void max_procesarFiltros(uint32_t ir) {
  max_rawSmooth = (1.0 - MAX_RAW_ALPHA) * max_rawSmooth + MAX_RAW_ALPHA * (float)ir;
  max_dcLevel = MAX_DC_ALPHA * max_dcLevel + (1.0 - MAX_DC_ALPHA) * max_rawSmooth;
  max_acSignal = max_rawSmooth - max_dcLevel;

#if INVERT_MAX_SIGNAL == 1
  max_acSignal = -max_acSignal;
#endif

  max_lpFast = max_lpFast + MAX_LP_FAST_ALPHA * (max_acSignal - max_lpFast);
  max_lpSlow = max_lpSlow + MAX_LP_SLOW_ALPHA * (max_acSignal - max_lpSlow);
  float band = max_lpFast - max_lpSlow;
  max_ppgFiltered = max_ppgFiltered + MAX_PPG_SMOOTH_ALPHA * (band - max_ppgFiltered);
  max_bpmFiltered = 0.68 * max_bpmFiltered + 0.32 * max_ppgFiltered;

  float a = fabs(max_ppgFiltered);
  if (a > max_acLevel) max_acLevel = 0.88 * max_acLevel + 0.12 * a;
  else max_acLevel = 0.995 * max_acLevel + 0.005 * a;
}

float max_promedioBPMRobusto() {
  if (max_bpmCount <= 0) return 0;
  float temp[MAX_BPM_AVG_N];
  for (int i = 0; i < max_bpmCount; i++) temp[i] = max_bpmBuffer[i];
  for (int i = 0; i < max_bpmCount - 1; i++) {
    for (int j = i + 1; j < max_bpmCount; j++) {
      if (temp[j] < temp[i]) { float aux = temp[i]; temp[i] = temp[j]; temp[j] = aux; }
    }
  }

  float suma = 0;
  int inicio = 0;
  int fin = max_bpmCount;
  if (max_bpmCount >= 5) { inicio = 1; fin = max_bpmCount - 1; }
  int n = 0;
  for (int i = inicio; i < fin; i++) { suma += temp[i]; n++; }
  if (n <= 0) return 0;
  return suma / n;
}

float max_desviacionBPM() {
  if (max_bpmCount < 2) return 999;
  float media = 0;
  for (int i = 0; i < max_bpmCount; i++) media += max_bpmBuffer[i];
  media /= max_bpmCount;
  float suma = 0;
  for (int i = 0; i < max_bpmCount; i++) {
    float d = max_bpmBuffer[i] - media;
    suma += d * d;
  }
  return sqrt(suma / max_bpmCount);
}

void max_procesarBPM(float signalValue) {
  unsigned long nowMs = millis();
  unsigned long nowUs = micros();
  float s = signalValue;

  if (s > 0) max_posLevel = 0.995 * max_posLevel + 0.005 * s;
  else max_negLevel = 0.995 * max_negLevel + 0.005 * (-s);

  if (max_negLevel > max_posLevel * 1.25) s = -s;

#if INVERT_MAX_SIGNAL == 1
  s = -s;
#endif

  if (s < 0) s = 0;

  float minThreshold = max_maxf(8.0, max_acLevel * 0.20);
  if (max_peakLevel < max_noiseLevel + minThreshold) max_peakLevel = max_noiseLevel + minThreshold;

  max_thresholdPulse = max_noiseLevel + 0.55 * (max_peakLevel - max_noiseLevel);
  if (max_thresholdPulse < minThreshold) max_thresholdPulse = minThreshold;

  const unsigned long ibiMinUs = IBI_SENSOR_MIN_MS * 1000UL;
  const unsigned long ibiMaxUs = IBI_SENSOR_MAX_MS * 1000UL;
  // Periodo refractario usado en detectores PPG para evitar doble conteo.
  const unsigned long maxRefractarioPPGUs = 300000UL;

  if (!max_inPeak) {
    bool periodoRefractarioCumplido =
      (max_lastAcceptedPeakTimeUs == 0) ||
      ((unsigned long)(nowUs - max_lastAcceptedPeakTimeUs) >
       max(ibiMinUs, maxRefractarioPPGUs));

    if (s > max_thresholdPulse && periodoRefractarioCumplido) {
      max_inPeak = true;
      max_candidatePeak = s;
      max_candidatePeakTime = nowMs;
      max_candidatePeakTimeUs = nowUs;
    } else {
      max_noiseLevel = 0.997 * max_noiseLevel + 0.003 * s;
    }
  } else {
    if (s > max_candidatePeak) {
      max_candidatePeak = s;
      max_candidatePeakTime = nowMs;
      max_candidatePeakTimeUs = nowUs;
    }

    if (s < max_thresholdPulse * 0.55) {
      max_inPeak = false;
      bool picoValido = max_candidatePeak > max_maxf(12.0, max_acLevel * 0.34);
      bool periodoValido =
        (max_lastAcceptedPeakTimeUs == 0) ||
        ((unsigned long)(max_candidatePeakTimeUs - max_lastAcceptedPeakTimeUs) > ibiMinUs);

      if (picoValido && periodoValido) {
        if (max_lastAcceptedPeakTimeUs > 0) {
          unsigned long ibiUs =
            (unsigned long)(max_candidatePeakTimeUs - max_lastAcceptedPeakTimeUs);

          if (ibiUs >= ibiMinUs && ibiUs <= ibiMaxUs) {
            float bpmInstantaneo = 60000000.0f / (float)ibiUs;
            bool saltoAceptable = true;

            if (max_bpmCount >= 3) {
              float bpmBase = max_promedioBPMRobusto();
              float saltoMaximo = max_bpmValido ?
                max(12.0f, bpmBase * 0.15f) :
                max(16.0f, bpmBase * 0.20f);
              if (bpmBase >= BPM_SENSOR_MIN && bpmBase <= BPM_SENSOR_MAX &&
                  fabsf(bpmInstantaneo - bpmBase) > saltoMaximo) {
                saltoAceptable = false;
              }
            }

            if (bpmInstantaneo >= BPM_SENSOR_MIN &&
                bpmInstantaneo <= BPM_SENSOR_MAX &&
                saltoAceptable) {
              max_bpmBuffer[max_bpmIndex] = bpmInstantaneo;
              max_bpmIndex++;
              if (max_bpmIndex >= MAX_BPM_AVG_N) max_bpmIndex = 0;
              if (max_bpmCount < MAX_BPM_AVG_N) max_bpmCount++;

              max_bpm = max_promedioBPMRobusto();
              float desv = max_desviacionBPM();
              if (max_bpmCount >= 5 && desv <= 12.0f && max_calidadSenalOK()) {
                max_bpmValido = true;
              }
            }
          }
        }

        max_lastAcceptedPeakTimeUs = max_candidatePeakTimeUs;
        max_lastAcceptedPeakTime = max_candidatePeakTime;
        registrarPicoMaxParaPTT(max_candidatePeakTime);
        max_peakLevel = 0.88f * max_peakLevel + 0.12f * max_candidatePeak;
      }
    }
  }

  if (max_lastAcceptedPeakTimeUs > 0 &&
      (unsigned long)(nowUs - max_lastAcceptedPeakTimeUs) > 3500000UL) {
    max_resetBPM();
  }
}

float max_calcularSpO2Aproximada(uint32_t red[], uint32_t ir[], int n) {
  double redSum = 0;
  double irSum = 0;
  uint32_t redMin = red[0], redMax = red[0], irMin = ir[0], irMax = ir[0];

  for (int i = 0; i < n; i++) {
    redSum += red[i];
    irSum += ir[i];
    if (red[i] < redMin) redMin = red[i];
    if (red[i] > redMax) redMax = red[i];
    if (ir[i] < irMin) irMin = ir[i];
    if (ir[i] > irMax) irMax = ir[i];
  }

  double redDC = redSum / n;
  double irDC = irSum / n;
  double redAC = (redMax - redMin) / 2.0;
  double irAC = (irMax - irMin) / 2.0;
  if (redDC <= 0 || irDC <= 0 || redAC <= 0 || irAC <= 0) return 0;

  double R = (redAC / redDC) / (irAC / irDC);
  float spo2Calc = 110.0 - 25.0 * R;
  return max_limitar(spo2Calc, 85.0, 100.0);
}

void max_guardarBufferSensor(uint32_t red, uint32_t ir) {
  max_redBuffer[max_bufferIndex] = red;
  max_irBuffer[max_bufferIndex] = ir;
  max_bufferIndex++;
  if (max_bufferIndex >= MAX_BUFFER_SIZE) max_bufferIndex = 0;
  if (max_samplesInBuffer < MAX_BUFFER_SIZE) max_samplesInBuffer++;
  max_samplesSinceAlgorithm++;
}

void max_copiarBufferOrdenado() {
  int start = max_bufferIndex;
  for (int i = 0; i < MAX_BUFFER_SIZE; i++) {
    int idx = (start + i) % MAX_BUFFER_SIZE;
    max_irOrdenado[i] = max_irBuffer[idx];
    max_redOrdenado[i] = max_redBuffer[idx];
  }
}

void max_ejecutarAlgoritmoMAX30102() {
  if (max_samplesInBuffer < MAX_BUFFER_SIZE) return;
  if (max_samplesSinceAlgorithm < MAX_ALGO_STEP) return;
  max_samplesSinceAlgorithm = 0;
  max_copiarBufferOrdenado();

  maxim_heart_rate_and_oxygen_saturation(
    max_irOrdenado,
    MAX_BUFFER_SIZE,
    max_redOrdenado,
    &max_spo2Alg,
    &max_validSPO2,
    &max_heartRateAlg,
    &max_validHeartRate
  );

  if (max_validHeartRate && max_heartRateAlg >= BPM_SENSOR_MIN && max_heartRateAlg <= BPM_SENSOR_MAX && max_calidadSenalOK()) {
    max_agregarResultado(max_resultadosHR, max_totalHR, (float)max_heartRateAlg);
  }

  if (max_validSPO2 && max_spo2Alg >= 85 && max_spo2Alg <= 100 && max_calidadSenalOK()) {
    max_agregarResultado(max_resultadosSpO2, max_totalSpO2, (float)max_spo2Alg);
  } else if (max_calidadSenalOK() &&
             max_spo2RobustCount >= 3 &&
             max_ultimaCalidadSpO2 >= 0.75f) {
    // El estimador pico-a-pico original se conserva como respaldo, pero solo
    // entra cuando coincide con la mediana robusta previa. Esto evita que un
    // solo artefacto fuerce 100 % o una caida falsa.
    float spo2Aprox = max_calcularSpO2Aproximada(max_redOrdenado, max_irOrdenado, MAX_BUFFER_SIZE);
    float valoresPrevios[MAX_SPO2_ROBUST_N];
    for (int i = 0; i < max_spo2RobustCount; i++) valoresPrevios[i] = max_spo2RobustBuffer[i];
    float medianaPrevia = max_medianaSpO2Local(valoresPrevios, max_spo2RobustCount);
    if (spo2Aprox >= 85 && spo2Aprox <= 100 &&
        fabsf(spo2Aprox - medianaPrevia) <= 2.0f) {
      max_agregarResultado(max_resultadosSpO2, max_totalSpO2, spo2Aprox);
    }
  }
  max_procesarVentanaSpO2Robusta();
}


float max_corregirHRSospechosa(float hr) {
  // En algunos casos el algoritmo del MAX30102 duplica picos secundarios y entrega valores altos
  // cuando el detector interno no alcanzó suficientes picos. Esta corrección suave evita BPM irreales
  // en reposo sin tocar la medición de SpO2.
  if (hr > BPM_SENSOR_MAX && max_totalBPMInterno < 2) {
    float corregido = hr * 0.78;
    if (corregido >= 65.0 && corregido <= 115.0) return corregido;
  }
  return hr;
}

float max_gauss(float x, float mu, float sigma, float amp);



// =====================================================
//      AUTOCORRELACION EXTENDIDA DEL MAX30102
// =====================================================
// Conserva 16 s de la componente PPG filtrada. Se consulta principalmente
// al finalizar, por lo que no aumenta la carga de CPU durante la adquisicion.
#define MAX_AUTOCORR_EXT_N 1600
float max_autocorrExtBuffer[MAX_AUTOCORR_EXT_N];
int max_autocorrExtIndex = 0;
int max_autocorrExtCount = 0;

unsigned long max_limiteMedicionActualMs() {
  return MAX_TOTAL_WAIT_MS + (extensionMAXActiva ? TIEMPO_EXTENSION_ESTABILIDAD_MS : 0UL);
}

void max_resetAutocorrelacionExtendida() {
  max_autocorrExtIndex = 0;
  max_autocorrExtCount = 0;
  for (int i = 0; i < MAX_AUTOCORR_EXT_N; i++) max_autocorrExtBuffer[i] = 0.0f;
}

void max_guardarMuestraAutocorrelacionExtendida(float muestra) {
  if (!max_fingerPresent || max_sensorSaturado || max_estabilizando || !isfinite(muestra)) return;
  if (muestra > 2000.0f) muestra = 2000.0f;
  if (muestra < -2000.0f) muestra = -2000.0f;
  max_autocorrExtBuffer[max_autocorrExtIndex] = muestra;
  max_autocorrExtIndex++;
  if (max_autocorrExtIndex >= MAX_AUTOCORR_EXT_N) max_autocorrExtIndex = 0;
  if (max_autocorrExtCount < MAX_AUTOCORR_EXT_N) max_autocorrExtCount++;
}

float max_calcularBPMAutocorrelacionExtendida(bool &ok, float &correlacionFinal) {
  ok = false;
  correlacionFinal = 0.0f;
  if (max_autocorrExtCount < 450) return 0.0f;

  int n = max_autocorrExtCount;
  int inicio = (n < MAX_AUTOCORR_EXT_N) ? 0 : max_autocorrExtIndex;
  double media = 0.0;
  for (int i = 0; i < n; i++) media += max_autocorrExtBuffer[(inicio + i) % MAX_AUTOCORR_EXT_N];
  media /= (double)n;

  int lagMin = (int)((max_sampleRate * 60.0f) / 220.0f);
  int lagMax = (int)ceilf((max_sampleRate * 60.0f) / 30.0f);
  if (lagMin < 1) lagMin = 1;
  if (lagMax >= n) lagMax = n - 1;

  double mejor = -1.0;
  int mejorLag = 0;
  for (int lag = lagMin; lag <= lagMax; lag++) {
    double num = 0.0, ea = 0.0, eb = 0.0;
    for (int i = lag; i < n; i += 2) {
      double a = max_autocorrExtBuffer[(inicio + i) % MAX_AUTOCORR_EXT_N] - media;
      double b = max_autocorrExtBuffer[(inicio + i - lag) % MAX_AUTOCORR_EXT_N] - media;
      num += a * b; ea += a * a; eb += b * b;
    }
    if (ea <= 0.0 || eb <= 0.0) continue;
    double c = num / sqrt(ea * eb);
    if (c > mejor) { mejor = c; mejorLag = lag; }
  }

  if (mejorLag <= 0 || mejor < 0.22) return 0.0f;
  float bpm = (max_sampleRate * 60.0f) / (float)mejorLag;
  if (bpm < BPM_SENSOR_MIN || bpm > BPM_SENSOR_MAX) return 0.0f;
  correlacionFinal = (float)mejor;
  ok = true;
  return bpm;
}

bool max_medicionSuficientementeEstable() {
  bool bpmOK = max_bpmListo || max_bpmCount >= 3 || max_totalHR >= 2 || max_bpmFallbackCount >= 3;
  bool spo2OK = max_spo2Listo || max_spo2RobustCount >= 3 || max_totalSpO2 >= 2;
  bool opticaOK = max_fingerPresent && !max_sensorSaturado &&
                  max_rawIR >= max_irMinQualityActual && max_rawIR <= max_irMaxQualityActual;
  return bpmOK && spo2OK && opticaOK;
}

float max_obtenerBPMRespaldoForzado() {
  bool okAutocorr = false;
  float correlacion = 0.0f;
  float bpmAutocorr = max_calcularBPMAutocorrelacionExtendida(okAutocorr, correlacion);
  if (okAutocorr) return bpmAutocorr;
  if (max_bpm >= BPM_SENSOR_MIN && max_bpm <= BPM_SENSOR_MAX) return max_bpm;
  if (max_bpmFallback >= BPM_SENSOR_MIN && max_bpmFallback <= BPM_SENSOR_MAX) return max_bpmFallback;
  if (max_validHeartRate && max_heartRateAlg >= BPM_SENSOR_MIN && max_heartRateAlg <= BPM_SENSOR_MAX)
    return (float)max_heartRateAlg;
  if (max_bpmCount > 0) {
    float v = max_promedioBPMRobusto();
    if (v >= BPM_SENSOR_MIN && v <= BPM_SENSOR_MAX) return v;
  }
  // Respaldo final adicional: conserva el ultimo BPM real que el MAX30102
  // habia aceptado antes de que la calidad cayera al final de la ventana.
  if (max_lastGoodBPM >= BPM_SENSOR_MIN && max_lastGoodBPM <= BPM_SENSOR_MAX)
    return max_lastGoodBPM;
  return 0.0f;
}

float max_obtenerSpO2RespaldoForzado() {
  if (max_spo2RobustCount > 0) {
    float valores[MAX_SPO2_ROBUST_N];
    for (int i = 0; i < max_spo2RobustCount; i++) valores[i] = max_spo2RobustBuffer[i];
    float mediana = max_medianaSpO2Local(valores, max_spo2RobustCount);
    if (mediana >= MAX_SPO2_MIN_TECNICO && mediana <= MAX_SPO2_MAX_TECNICO) return mediana;
  }
  if (max_validSPO2 && max_spo2Alg >= MAX_SPO2_MIN_TECNICO && max_spo2Alg <= 100)
    return max_calibrarSpO2ConReferencia((float)max_spo2Alg);
  if (max_samplesInBuffer >= MAX_BUFFER_SIZE) {
    max_copiarBufferOrdenado();
    float aproximada = max_calcularSpO2Aproximada(max_redOrdenado, max_irOrdenado, MAX_BUFFER_SIZE);
    if (aproximada >= MAX_SPO2_MIN_TECNICO && aproximada <= 100.0f)
      return max_calibrarSpO2ConReferencia(aproximada);
  }

  // Respaldo final despues de los +10 s: si no se completo una ventana de
  // 100 muestras, se calcula sobre las muestras reales disponibles. Solo se
  // activa al congelar una medicion no confiable; no reemplaza el algoritmo
  // principal cuando este si produjo un SpO2 valido.
  if (max_samplesInBuffer >= 25) {
    uint32_t redParcial[MAX_BUFFER_SIZE];
    uint32_t irParcial[MAX_BUFFER_SIZE];
    int n = min(max_samplesInBuffer, MAX_BUFFER_SIZE);

    if (max_samplesInBuffer < MAX_BUFFER_SIZE) {
      for (int i = 0; i < n; i++) {
        redParcial[i] = max_redBuffer[i];
        irParcial[i] = max_irBuffer[i];
      }
    } else {
      max_copiarBufferOrdenado();
      for (int i = 0; i < n; i++) {
        redParcial[i] = max_redOrdenado[i];
        irParcial[i] = max_irOrdenado[i];
      }
    }

    float aproximadaParcial = max_calcularSpO2Aproximada(redParcial, irParcial, n);
    if (aproximadaParcial >= MAX_SPO2_MIN_TECNICO && aproximadaParcial <= MAX_SPO2_MAX_TECNICO)
      return max_calibrarSpO2ConReferencia(aproximadaParcial);
  }
  return 0.0f;
}

float max_ppgVisualDesdeFaseMejorada(float fase) {
  float y = 0.0f;
  // Pico sistolico ancho, descenso, incisura dicrota y segunda onda.
  y += max_gauss(fase, 0.02f, 0.050f, 1.00f);
  y += max_gauss(fase, 0.12f, 0.115f, 0.34f);
  y += max_gauss(fase, 0.31f, 0.050f, -0.17f);
  y += max_gauss(fase, 0.42f, 0.080f, 0.28f);
  y += max_gauss(fase, 0.68f, 0.180f, 0.06f);
  y -= 0.10f;
  return y;
}

// Consenso final del MAX30102. Combina detectores que ya existen en el codigo
// y evita que un unico estimador con picos extra domine el resultado congelado.
// No modifica SpO2 ni los filtros opticos.
float max_resolverBPMFinalRobusto(
  float hrInterno,
  float hrAlg,
  float hrFallback,
  bool autoOK,
  float hrAuto,
  float autoCorr,
  bool &ok
) {
  ok = false;

  float valores[4];
  float pesos[4];
  int n = 0;

  if (hrInterno >= BPM_SENSOR_MIN && hrInterno <= BPM_SENSOR_MAX) {
    valores[n] = hrInterno;
    pesos[n] = 1.00f;
    n++;
  }

  if (hrAlg >= BPM_SENSOR_MIN && hrAlg <= BPM_SENSOR_MAX) {
    valores[n] = hrAlg;
    pesos[n] = 1.00f;
    n++;
  }

  // checkForBeat se considera evidencia independiente y recibe un peso algo
  // mayor porque normalmente rechaza mejor un pico dicroto aislado.
  if (hrFallback >= BPM_SENSOR_MIN && hrFallback <= BPM_SENSOR_MAX) {
    valores[n] = hrFallback;
    pesos[n] = 1.20f;
    n++;
  }

  if (autoOK && autoCorr >= 0.28f &&
      hrAuto >= BPM_SENSOR_MIN && hrAuto <= BPM_SENSOR_MAX) {
    valores[n] = hrAuto;
    pesos[n] = 0.85f + 0.90f * min(1.0f, autoCorr);
    n++;
  }

  if (n <= 0) return 0.0f;
  if (n == 1) {
    ok = true;
    return valores[0];
  }

  float mejorCentro = valores[0];
  float mejorScore = -1.0f;
  int mejorCoincidencia = 0;

  for (int i = 0; i < n; i++) {
    float tolerancia = max(8.0f, valores[i] * 0.085f);
    float score = 0.0f;
    int coincidencias = 0;

    for (int j = 0; j < n; j++) {
      if (fabsf(valores[j] - valores[i]) <= tolerancia) {
        score += pesos[j];
        coincidencias++;
      }
    }

    // Si otro estimador esta aproximadamente a 2x/3x, se da una pequena
    // preferencia al valor bajo, compatible con doble conteo de picos.
    for (int j = 0; j < n; j++) {
      if (valores[j] <= valores[i]) continue;
      float relacion = valores[j] / valores[i];
      if ((relacion >= 1.78f && relacion <= 2.22f) ||
          (relacion >= 2.72f && relacion <= 3.28f)) {
        score += 0.22f * pesos[j];
      }
    }

    if (coincidencias > mejorCoincidencia ||
        (coincidencias == mejorCoincidencia && score > mejorScore) ||
        (coincidencias == mejorCoincidencia &&
         fabsf(score - mejorScore) < 0.0001f &&
         valores[i] < mejorCentro)) {
      mejorCoincidencia = coincidencias;
      mejorScore = score;
      mejorCentro = valores[i];
    }
  }

  if (mejorCoincidencia >= 2) {
    float tolerancia = max(8.0f, mejorCentro * 0.085f);
    double suma = 0.0;
    double sumaPesos = 0.0;

    for (int i = 0; i < n; i++) {
      if (fabsf(valores[i] - mejorCentro) <= tolerancia) {
        suma += (double)valores[i] * (double)pesos[i];
        sumaPesos += (double)pesos[i];
      }
    }

    if (sumaPesos > 0.0) {
      float resultado = (float)(suma / sumaPesos);
      if (resultado >= BPM_SENSOR_MIN && resultado <= BPM_SENSOR_MAX) {
        ok = true;
        return resultado;
      }
    }
  }

  // Si no existe un grupo de dos estimadores, se usa el de mayor peso.
  // En empate se conserva el menor para no favorecer un pico extra.
  int mejor = 0;
  for (int i = 1; i < n; i++) {
    if (pesos[i] > pesos[mejor] + 0.02f ||
        (fabsf(pesos[i] - pesos[mejor]) <= 0.02f &&
         valores[i] < valores[mejor])) {
      mejor = i;
    }
  }

  ok = true;
  return valores[mejor];
}
void max_congelarMedicion() {
  if (max_medicionCongelada) return;

  max_medicionCongelada = true;
  max_tiempoCongelado = millis();

  float hrInterno = 0;
  float hrAlg = 0;
  float hrFallback = 0;
  float hrUltimoBueno = 0;
  float sp = 0;

  if (max_totalBPMInterno >= 5) hrInterno = max_promedioFiltrado(max_resultadosBPMInterno, max_totalBPMInterno, 8.0);
  if (max_totalHR >= 3) hrAlg = max_promedioFiltrado(max_resultadosHR, max_totalHR, 10.0);
  if (hrAlg > 0) hrAlg = max_corregirHRSospechosa(hrAlg);
  if (max_bpmFallbackCount >= 4) hrFallback = max_promedioFallbackBPM();
  if (max_lastGoodBPM >= BPM_SENSOR_MIN && max_lastGoodBPM <= BPM_SENSOR_MAX) hrUltimoBueno = max_lastGoodBPM;

  bool hrInternoOK = (hrInterno >= BPM_SENSOR_MIN && hrInterno <= BPM_SENSOR_MAX);
  bool hrAlgOK = (hrAlg >= BPM_SENSOR_MIN && hrAlg <= BPM_SENSOR_MAX);
  bool hrFallbackOK = (hrFallback >= BPM_SENSOR_MIN && hrFallback <= BPM_SENSOR_MAX);
  bool hrFinalOK = (max_bpmFinal >= BPM_SENSOR_MIN && max_bpmFinal <= BPM_SENSOR_MAX);
  bool hrUltimoBuenoOK = (hrUltimoBueno >= BPM_SENSOR_MIN && hrUltimoBueno <= BPM_SENSOR_MAX);

  if (hrInternoOK && hrAlgOK) {
    // Si ambos metodos coinciden, se promedia. Si difieren, se toma el valor mas conservador
    // para evitar dobles conteos del MAX30102 por picos secundarios.
    if (fabs(hrInterno - hrAlg) <= 16.0) max_bpmCongelado = 0.70 * hrInterno + 0.30 * hrAlg;
    else max_bpmCongelado = min(hrInterno, hrAlg);
  }
  else if (hrInternoOK && hrFallbackOK) max_bpmCongelado = 0.70f * hrInterno + 0.30f * hrFallback;
  else if (hrAlgOK && hrFallbackOK) max_bpmCongelado = 0.65f * hrAlg + 0.35f * hrFallback;
  else if (hrInternoOK) max_bpmCongelado = hrInterno;
  else if (hrFallbackOK) max_bpmCongelado = hrFallback;
  else if (hrFinalOK) max_bpmCongelado = max_bpmFinal;
  else if (hrAlgOK) max_bpmCongelado = hrAlg;
  else if (hrUltimoBuenoOK) max_bpmCongelado = hrUltimoBueno;
  else if (max_validHeartRate && max_heartRateAlg >= BPM_SENSOR_MIN && max_heartRateAlg <= BPM_SENSOR_MAX) max_bpmCongelado = (float)max_heartRateAlg;
  else max_bpmCongelado = 0;

  // Verificacion de periodicidad independiente antes de congelar. Si el
  // detector por picos esta exactamente en 2x/3x y la autocorrelacion tiene
  // calidad suficiente, se corrige el armonico en vez de publicar el pico.
  bool maxAutoFreezeOK = false;
  float maxAutoFreezeCorr = 0.0f;
  float maxAutoFreezeBPM =
    max_calcularBPMAutocorrelacionExtendida(maxAutoFreezeOK, maxAutoFreezeCorr);

  // Consenso de los estimadores finales del MAX30102. Si dos metodos
  // independientes forman un grupo estable, ese grupo sustituye al valor
  // preliminar. Esto reduce falsos BPM altos causados por picos secundarios.
  bool maxConsensoFinalOK = false;
  float maxConsensoFinal = max_resolverBPMFinalRobusto(
    hrInterno,
    hrAlg,
    hrFallback,
    maxAutoFreezeOK,
    maxAutoFreezeBPM,
    maxAutoFreezeCorr,
    maxConsensoFinalOK
  );
  if (maxConsensoFinalOK &&
      maxConsensoFinal >= BPM_SENSOR_MIN &&
      maxConsensoFinal <= BPM_SENSOR_MAX) {
    max_bpmCongelado = maxConsensoFinal;
  }

  if (max_bpmCongelado >= BPM_SENSOR_MIN &&
      max_bpmCongelado <= BPM_SENSOR_MAX &&
      maxAutoFreezeOK && maxAutoFreezeCorr >= 0.40f &&
      maxAutoFreezeBPM >= BPM_SENSOR_MIN &&
      maxAutoFreezeBPM <= BPM_SENSOR_MAX) {

    float relacionAuto = max_bpmCongelado / maxAutoFreezeBPM;
    if ((relacionAuto >= 1.78f && relacionAuto <= 2.22f) ||
        (relacionAuto >= 2.72f && relacionAuto <= 3.28f)) {
      max_bpmCongelado = maxAutoFreezeBPM;
      maxBPMValorRespaldoForzado = true;
      Serial.println("MAX30102: armonico de BPM corregido por autocorrelacion.");
    } else if (fabsf(max_bpmCongelado - maxAutoFreezeBPM) <= 8.0f) {
      max_bpmCongelado =
        0.70f * max_bpmCongelado + 0.30f * maxAutoFreezeBPM;
    }
  }

  max_bpmCongeladoValido = (max_bpmCongelado >= BPM_SENSOR_MIN && max_bpmCongelado <= BPM_SENSOR_MAX);

  if (!max_bpmCongeladoValido) {
    float respaldoBPM = max_obtenerBPMRespaldoForzado();
    if (respaldoBPM >= BPM_SENSOR_MIN && respaldoBPM <= BPM_SENSOR_MAX) {
      max_bpmCongelado = respaldoBPM;
      max_bpmCongeladoValido = true;
      maxBPMValorRespaldoForzado = true;
    }
  }

  if (max_totalSpO2 >= 4) sp = max_promedioFiltrado(max_resultadosSpO2, max_totalSpO2, 2.0);
  else if (max_spo2Final >= 85 && max_spo2Final <= 100) sp = max_spo2Final;

  if (sp >= 85 && sp <= 100) {
    max_spo2Congelado = sp;
    max_spo2CongeladoValido = true;
  } else {
    max_spo2Congelado = 0;
    max_spo2CongeladoValido = false;
  }

  if (sp >= MAX_SPO2_MIN_TECNICO && sp < 85.0f) {
    max_spo2Congelado = sp;
    max_spo2CongeladoValido = true;
  }

  bool max_spo2RobustoOKCongelado = false;
  float max_spo2DispersionCongelada = 999.0f;
  float max_spo2RobustoCongelado = max_calcularSpO2RobustaFinal(
    max_spo2RobustoOKCongelado,
    max_spo2DispersionCongelada
  );
  if (max_spo2RobustoOKCongelado) {
    max_spo2Congelado = max_spo2RobustoCongelado;
    max_spo2CongeladoValido = true;
  }

  if (!max_spo2CongeladoValido) {
    float respaldoSpO2 = max_obtenerSpO2RespaldoForzado();
    if (respaldoSpO2 >= MAX_SPO2_MIN_TECNICO && respaldoSpO2 <= MAX_SPO2_MAX_TECNICO) {
      max_spo2Congelado = respaldoSpO2;
      max_spo2CongeladoValido = true;
      maxSpO2ValorRespaldoForzado = true;
    }
  }

  if (max_spo2CongeladoValido) {
    max_spo2Congelado = max_redondearSpO2MedioAbajo(max_spo2Congelado);
  }

  max_bpmFinal = max_bpmCongelado;
  max_bpmListo = max_bpmCongeladoValido;
  max_spo2Final = max_spo2Congelado;
  max_spo2Listo = max_spo2CongeladoValido;
  max_graphActive = (max_fingerPresent && !max_sensorSaturado && maxGraphCount > 2);

  // Se agrega sin sustituir ningun estimador existente. En este instante el
  // dedo aun esta colocado, por lo que la calidad optica puede congelarse.
  congelarFiabilidadBPMMAX();

  // La lectura ya quedo congelada; mantener los LEDs encendidos ya no aporta
  // informacion y solo agrega consumo/calor.
  max_apagarLEDsReposo();

  Serial.println();
  Serial.println("========== MAX30102 CONGELADO ==========");
  Serial.print("BPM MAX30102: "); if (max_bpmCongeladoValido) Serial.println(max_bpmCongelado, 1); else Serial.println("--");
  Serial.print("BPM respaldo checkForBeat: ");
  if (max_bpmFallbackValido) Serial.println(max_bpmFallback, 1); else Serial.println("--");
  Serial.print("SpO2: "); if (max_spo2CongeladoValido) Serial.println(max_spo2Congelado, 1); else Serial.println("--");
  Serial.print("SpO2 diag | R: "); Serial.print(max_ultimoRatioRSpO2, 3);
  Serial.print(" | Corr RED/IR: "); Serial.print(max_ultimaCorrelacionSpO2, 3);
  Serial.print(" | PI IR: "); Serial.print(max_ultimoPIIrSpO2, 3);
  Serial.print("% | Movimiento: "); Serial.print(max_ultimoMovimientoSpO2, 3);
  Serial.print(" | Calidad: "); Serial.print(max_ultimaCalidadSpO2 * 100.0f, 0);
  Serial.println("%");
  Serial.println("MAX30102 finalizado. El sensor de pulso del lobulo continua hasta completar su medicion.");
  Serial.println("========================================");
}

void max_actualizarResultadosFinales() {
  if (max_medicionCongelada) {
    max_bpmFinal = max_bpmCongelado;
    max_bpmListo = max_bpmCongeladoValido;
    max_spo2Final = max_spo2Congelado;
    max_spo2Listo = max_spo2CongeladoValido;
    return;
  }

  unsigned long elapsed = max_fingerPresent ? (millis() - max_fingerDetectedTime) : 0;
  bool tiempoMaximoCumplido = max_fingerPresent && (elapsed >= MAX_TOTAL_WAIT_MS);
  bool despuesEstabilizar = max_fingerPresent && (elapsed >= MAX_STABILIZE_TIME_MS);

  if (max_totalHR > 0) max_bpmAlgPromedio = max_promedioFiltrado(max_resultadosHR, max_totalHR, 14.0);

  float candidatoBPM = 0;

  if (max_bpmValido && max_bpm >= BPM_SENSOR_MIN && max_bpm <= BPM_SENSOR_MAX) {
    candidatoBPM = max_bpm;
  } else if (max_bpmCount >= 3 && despuesEstabilizar && max_calidadSenalOK()) {
    float bpmTemp = max_promedioBPMRobusto();
    float desv = max_desviacionBPM();
    if (bpmTemp >= BPM_SENSOR_MIN && bpmTemp <= BPM_SENSOR_MAX && desv <= 22.0) candidatoBPM = bpmTemp;
  } else if (max_totalHR >= 1 && despuesEstabilizar && max_bpmAlgPromedio >= BPM_SENSOR_MIN && max_bpmAlgPromedio <= BPM_SENSOR_MAX) {
    candidatoBPM = max_bpmAlgPromedio;
  } else if (tiempoMaximoCumplido && max_totalHR >= 1 && max_bpmAlgPromedio >= BPM_SENSOR_MIN && max_bpmAlgPromedio <= BPM_SENSOR_MAX) {
    candidatoBPM = max_bpmAlgPromedio;
  }

  if (candidatoBPM <= 0.0f && max_bpmFallbackCount >= 2 &&
      max_bpmFallback >= BPM_SENSOR_MIN && max_bpmFallback <= BPM_SENSOR_MAX &&
      max_fingerPresent && !max_sensorSaturado) {
    candidatoBPM = max_bpmFallback;
  }

  if (candidatoBPM >= BPM_SENSOR_MIN && candidatoBPM <= BPM_SENSOR_MAX &&
      (max_calidadSenalOK() || max_bpmFallbackValido)) {
    if (max_bpmFinal <= 0) max_bpmFinal = candidatoBPM;
    else {
      float delta = candidatoBPM - max_bpmFinal;
      if (fabs(delta) > 18.0) candidatoBPM = max_bpmFinal + ((delta > 0) ? 8.0 : -8.0);
      max_bpmFinal = 0.92 * max_bpmFinal + 0.08 * candidatoBPM;
    }

    static unsigned long lastBPMGuardado = 0;
    if (millis() - lastBPMGuardado >= 550) {
      lastBPMGuardado = millis();
      max_agregarResultado(max_resultadosBPMInterno, max_totalBPMInterno, max_bpmFinal);
    }

    max_lastGoodBPM = max_bpmFinal;
    max_lastGoodBPMTime = millis();
    max_bpmListo = true;
  } else {
    if (max_lastGoodBPM > 0 && millis() - max_lastGoodBPMTime < 5000 && max_calidadSenalOK()) {
      max_bpmFinal = max_lastGoodBPM;
      max_bpmListo = true;
    } else {
      max_bpmFinal = 0;
      max_bpmListo = false;
    }
  }

  if ((max_totalSpO2 >= 1 && despuesEstabilizar) || (tiempoMaximoCumplido && max_totalSpO2 >= 1)) {
    float sp = max_promedioFiltrado(max_resultadosSpO2, max_totalSpO2, 2.5);
    if (sp >= 85 && sp <= 100 && max_calidadSenalOK()) {
      if (max_spo2Final <= 0) max_spo2Final = sp;
      else max_spo2Final = 0.90 * max_spo2Final + 0.10 * sp;
      max_spo2Listo = true;
    } else {
      max_spo2Final = 0;
      max_spo2Listo = false;
    }
  } else {
    max_spo2Final = 0;
    max_spo2Listo = false;
  }
  max_aplicarSpO2RobustaActual();
}

float max_gauss(float x, float mu, float sigma, float amp) {
  float d = x - mu;
  if (d > 0.5) d -= 1.0;
  if (d < -0.5) d += 1.0;
  return amp * exp(-0.5 * (d / sigma) * (d / sigma));
}

float max_ecgVisualDesdeFase(float fase) {
  float y = 0.0;
  y += max_gauss(fase, 0.13,  0.030,  0.08);
  y += max_gauss(fase, 0.305, 0.012, -0.10);
  y += max_gauss(fase, 0.335, 0.010,  1.10);
  y += max_gauss(fase, 0.370, 0.016, -0.50);
  y += max_gauss(fase, 0.610, 0.080,  0.30);
  return y;
}

void max_procesarMuestra(uint32_t red, uint32_t ir) {
  max_rawRED = red;
  max_rawIR = ir;

  max_actualizarEstadoDedo(max_rawIR, max_rawRED);

  if (!max_previousFingerPresent && max_fingerPresent) {
    Serial.println("Dedo detectado en MAX30102. Estabilizando senal...");
    max_fingerDetectedTime = millis();
    max_estabilizando = true;
    max_resetBPM();
    max_resetDatos();
    max_resetFiltrosConValor(max_rawIR);
    max_perfilOptico = MAX_PERFIL_MEDIO;
    max_aplicarPerfilOptico();
    max_graphActive = false;
    limpiarGraficaMAX();
  }

  if (max_previousFingerPresent && !max_fingerPresent) {
    Serial.println("Dedo retirado del MAX30102.");
    max_estabilizando = false;
    if (!max_medicionCongelada) {
      max_resetBPM();
      max_resetDatos();
      max_resetFiltrosConValor(max_rawIR);
      limpiarGraficaMAX();
    }
    max_graphActive = false;
  }

  max_previousFingerPresent = max_fingerPresent;

  if (max_medicionCongelada) {
    max_graphActive = (max_fingerPresent && !max_sensorSaturado && maxGraphCount > 2);
    return;
  }

  if (!max_fingerPresent || max_sensorSaturado) {
    max_graphActive = false;
    return;
  }

  unsigned long elapsed = millis() - max_fingerDetectedTime;
  max_estabilizando = (elapsed < MAX_STABILIZE_TIME_MS);

  max_procesarFiltros(max_rawIR);
  max_guardarMuestraAutocorrelacionExtendida(max_ppgFiltered);
  max_actualizarPerfilOptico();
  max_ajustarLEDautomatico();
  max_procesarBPM(max_bpmFiltered);
  max_procesarFallbackBeat(max_rawIR);

  max_guardarBufferSensor(red, ir);
  max_ejecutarAlgoritmoMAX30102();
  max_actualizarResultadosFinales();

  if (!max_medicionCongelada && elapsed >= MAX_TOTAL_WAIT_MS && !extensionMAXEvaluada) {
    extensionMAXEvaluada = true;
    extensionMAXActiva = !max_medicionSuficientementeEstable();
    if (extensionMAXActiva) {
      Serial.println("MAX30102 aun no consolida BPM/SpO2. Se agregan 10 segundos.");
      return;
    }
  }

  if (extensionMAXActiva && elapsed < MAX_TOTAL_WAIT_MS + TIEMPO_EXTENSION_ESTABILIDAD_MS) {
    return;
  }

  if (!max_medicionCongelada && elapsed >= MAX_TOTAL_WAIT_MS) max_congelarMedicion();

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 900) {
    lastPrint = millis();
    Serial.print("MAX | Tiempo: "); Serial.print(elapsed / 1000.0, 1);
    Serial.print(" s | BPM: "); if (max_bpmListo) Serial.print(max_bpmFinal, 1); else Serial.print("--");
    Serial.print(" | SpO2: "); if (max_spo2Listo) Serial.print(max_spo2Final, 1); else Serial.print("--");
    Serial.print(" | IR: "); Serial.print(max_rawIR);
    Serial.print(" | AC: "); Serial.print(max_acLevel, 1);
    Serial.print(" | LED: "); Serial.print(max_ledBrightness);
    Serial.print(" | Perfil: "); Serial.println(max_nombrePerfilOptico());
  }
}

void max_actualizarGrafica() {
  if (max_medicionCongelada) {
    max_graphActive = (max_fingerPresent && !max_sensorSaturado && maxGraphCount > 2);
    max_previousGraphActive = max_graphActive;
    return;
  }

  static unsigned long lastPlot = 0;
  unsigned long now = micros();
  if (now - lastPlot < MAX_PLOT_TS_US) return;
  lastPlot += MAX_PLOT_TS_US;

  max_actualizarResultadosFinales();

  unsigned long elapsed = max_fingerPresent ? (millis() - max_fingerDetectedTime) : 0;
  bool despuesEstabilizar = max_fingerPresent && elapsed >= MAX_STABILIZE_TIME_MS;

  float bpmParaGrafica = 0;
  if (max_bpmListo && max_bpmFinal >= BPM_SENSOR_MIN && max_bpmFinal <= BPM_SENSOR_MAX) bpmParaGrafica = max_bpmFinal;
  else if (max_bpmCount >= 2 && despuesEstabilizar && max_calidadSenalOK()) {
    float temp = max_promedioBPMRobusto();
    if (temp >= BPM_SENSOR_MIN && temp <= BPM_SENSOR_MAX) bpmParaGrafica = temp;
  }

  bool puedeGraficar = max_fingerPresent && !max_sensorSaturado && !max_estabilizando && max_calidadSenalOK() && bpmParaGrafica >= BPM_SENSOR_MIN && bpmParaGrafica <= BPM_SENSOR_MAX;
  max_graphActive = puedeGraficar;

  if (!max_graphActive) {
    max_previousGraphActive = false;
    return;
  }

  if (!max_previousGraphActive && max_graphActive) {
    limpiarGraficaMAX();
    max_ecgPhase = 0;
  }

  max_bpmGraficaActual = 0.90 * max_bpmGraficaActual + 0.10 * bpmParaGrafica;
  if (max_bpmGraficaActual < BPM_SENSOR_MIN || max_bpmGraficaActual > BPM_SENSOR_MAX) max_bpmGraficaActual = bpmParaGrafica;

  max_ecgPhase += (max_bpmGraficaActual / 60.0) / MAX_PLOT_FS;
  while (max_ecgPhase >= 1.0) max_ecgPhase -= 1.0;

  float y = max_ecgVisualDesdeFase(max_ecgPhase);
  y = max_ppgVisualDesdeFaseMejorada(max_ecgPhase);
  float plotPulse = 2048.0 + y * 620.0;
  if (plotPulse < 700) plotPulse = 700;
  if (plotPulse > 3400) plotPulse = 3400;

  agregarGraficaMAX((int)plotPulse);
  max_previousGraphActive = max_graphActive;
}

// =====================================================
//              SENSOR DE PULSO ANALOGICO - CONFIG
// =====================================================
// BLOQUE CORREGIDO: solo se modifica la etapa del sensor de pulso.
// La etapa MAX30102 queda igual. Este bloque usa:
// - filtro paso banda simple para quitar deriva de DC,
// - deteccion de picos por umbral adaptativo,
// - grafica real filtrada durante validacion,
// - grafica reconstruida y estable cuando ya hay BPM,
// - respaldo de BPM cuando existe señal analogica fuerte pero no se lograron suficientes picos.

const float PULSE_FS = 100.0;
const unsigned long PULSE_TS_US = (unsigned long)(1000000.0 / PULSE_FS);

// La interfaz principal recibe 25 puntos/s y conserva solo los ultimos
// ~7.2 s. Esto hace cada pulso mas ancho y reduce el JSON enviado por Wi-Fi.
const int PULSE_PLOT_DECIMATION_ORIGINAL = 4;
const int PULSE_PLOT_DECIMATION = 4;  // 25 puntos/s para una PPG visible y continua
const bool PULSE_USAR_GRAFICA_RECONSTRUIDA = false; // solo señal PPG real
int pulse_plotDecimationCounter = 0;

// Divisor visual desactivado: Fs=100 Hz y DECIMATION=4 entregan 25 puntos/s.
// La deteccion cardiaca continua trabajando a 100 Hz.
const uint8_t PULSE_GRAFICA_LENTA_DIVISOR = 1; // no adelgazar visualmente la onda
uint8_t pulse_graficaLentaContador = 0;

// Filtros para sensor analogico.
// baseline: quita DC lento. fast/slow: forma un paso banda aproximado para pulsos.
const float PULSE_RAW_ALPHA      = 0.25;
const float PULSE_BASELINE_ALPHA = 0.9988;
const float PULSE_FAST_ALPHA     = 0.22;
const float PULSE_SLOW_ALPHA     = 0.018;
const float PULSE_SMOOTH_ALPHA   = 0.30;

// Ajustes para lobulo de oreja. La senal util suele ser pequena, pero cuando hay movimiento
// aparecen picos grandes; por eso se valida por intervalos entre picos.
const float PULSE_SENSOR_AC_MIN     = 2.0;
const float PULSE_SENSOR_AC_RELEASE = 0.8;
const float PULSE_HUMAN_AC_MIN      = 5.0;
const float PULSE_MAX_MOTION_AC     = 900.0;
const float PULSE_MIN_THRESHOLD     = 3.0;

const unsigned long PULSE_STABILIZE_TIME_MS = 2200;
const unsigned long PULSE_FREEZE_TIME_MS    = 20000;


// Limite dinamico: conserva 20 s originales y agrega una unica ventana de
// 10 s solo cuando aun no hay estabilidad suficiente.
unsigned long pulse_limiteMedicionActualMs() {
  return PULSE_FREEZE_TIME_MS + (extensionPulsoActiva ? TIEMPO_EXTENSION_ESTABILIDAD_MS : 0UL);
}

// Presentacion morfologica sincronizada con el ritmo medido. El BPM y el PTT
// continúan calculandose exclusivamente desde las señales originales.
const bool PULSE_GRAFICA_MORFOLOGICA_AVANZADA = false; // no mezclar una onda sintetica con la señal real
const unsigned long PULSE_GRAFICA_MORFO_TS_US = 50000UL; // 20 puntos/s
unsigned long pulse_ultimoPlotMorfologicoUs = 0;

// =====================================================
//  BPM PRINCIPAL EXCLUSIVO DEL SENSOR DE PULSO DEL LOBULO
// =====================================================
// El MAX30102 conserva su BPM interno para diagnostico y para los calculos
// experimentales que ya existian, pero el BPM mostrado, enviado al servidor
// y utilizado por el triaje procede exclusivamente de la señal analogica
// capturada en GPIO35. Si el lobulo no produce una lectura valida, el sistema
// mostrara BPM no disponible en lugar de sustituirlo por el MAX30102.
const bool PULSE_BPM_SIN_RESPALDO_MAX30102 = true;

// Los primeros 10 segundos se usan solo para estabilizar el contacto y los
// filtros antes de aceptar BPM. La grafica guia cruda si conserva esta fase.
// Valor original conservado como referencia: PULSE_GRAFICA_INICIO_RAPIDO_MS = 5000UL.
const unsigned long PULSE_GRAFICA_INICIO_RAPIDO_MS = 10000UL;
const unsigned long PULSE_GRACIA_REBASELINE_MS = 650UL;

// =====================================================
//  ESTABILIZACION ADICIONAL SOLICITADA PARA EL LOBULO
// =====================================================
// Se conservan intactos los tiempos originales. A ellos se agregan 10 s
// de estabilizacion previa antes de aceptar IBI/BPM. Los filtros y la deteccion
// de presencia siguen leyendo durante este tiempo para que la linea base, la
// amplitud y el contacto se estabilicen.
// Valor original conservado como referencia: PULSE_ESTABILIZACION_ADICIONAL_MS = 5000UL.
const unsigned long PULSE_ESTABILIZACION_ADICIONAL_MS = 10000UL;


#define PULSE_BPM_RELIABLE_N 30
#define PULSE_BPM_AVG_N      10

unsigned long pulse_lastSample = 0;


// =====================================================
//  ADAPTACION ADITIVA DEL ALGORITMO CLASICO PULSE SENSOR
//  MUESTREO FIJO DE 200 Hz + PICO/VALLE/UMBRAL ADAPTATIVO
// =====================================================
// REVISION DE PRECISION 2026-08-18 (solo sensor del lobulo):
// - se mantienen 200 Hz / 5 ms;
// - se interpola el instante de cruce del umbral entre dos muestras;
// - los IBI del detector temporizado se consolidan con mediana + MAD;
// - se eliminan IBI aislados y dobles picos en vez de rellenar/corregir datos;
// - el segundo latido ya no replica artificialmente un mismo IBI 10 veces;
// - se exige un minimo de intervalos reales consistentes antes de validar BPM.
// Las rutinas MAX30102, MLX90614, HX711, HC-SR04, SpO2 y sus filtros no se modifican.
// Este bloque NO elimina el detector original de 100 Hz. Se agrega un
// segundo camino de adquisicion inspirado en el codigo clasico de PulseSensor:
// - una muestra real cada 5 ms (200 Hz), independiente del loop(), WiFi y web;
// - seguimiento de pico P, valle T y umbral dinamico al 50 % de la amplitud;
// - IBI calculado entre cruces validos y promedio de los ultimos 10 IBI;
// - rechazo adicional de dobles picos y de intervalos aislados incompatibles.
// El detector original se conserva y ambos resultados se reconcilian antes
// de registrar/congelar el BPM del lobulo.
const bool PULSE_USAR_MUESTREO_FIJO_500HZ = false; // se elimina la tarea extra de 200 Hz y la doble lectura ADC
const uint32_t PULSE_MUESTREO_FIJO_PERIODO_US = 5000UL;
const float PULSE_MUESTREO_FIJO_FS = 200.0f;
const float PULSE_TIMER_AC_MIN = 2.2f;
const float PULSE_TIMER_AC_MANTENER = 1.0f;
const float PULSE_TIMER_AMPLITUD_MIN = 4.0f;
const float PULSE_TIMER_AMPLITUD_MAX = 1200.0f;
const uint32_t PULSE_TIMER_SIN_LATIDO_RESET_MS = 3500UL;

// Criterios robustos exclusivos del detector temporizado del lobulo.
const uint8_t PULSE_TIMER_MIN_LATIDOS_VALIDOS = 5;
const uint8_t PULSE_TIMER_MIN_IBI_ROBUSTOS = 4;
const float PULSE_TIMER_CV_MAX_CONFIABLE = 0.14f;
const float PULSE_TIMER_FRACCION_MIN_CONSISTENTE = 0.65f;
const float PULSE_TIMER_TOLERANCIA_IBI_REL = 0.22f;
const float PULSE_TIMER_TOLERANCIA_IBI_MIN_MS = 45.0f;
const float PULSE_TIMER_TOLERANCIA_IBI_MAX_MS = 300.0f;

// La ruta temporizada de 200 Hz queda desactivada para reducir carga de CPU.
// Se conserva un buffer pequeño solo para mantener compatibilidad con las
// funciones de diagnostico existentes.
#define PULSE_TIMER_RING_SIZE 256 // ruta 200 Hz desactivada; buffer minimo por compatibilidad
#define PULSE_TIMER_RING_MASK (PULSE_TIMER_RING_SIZE - 1)
#define PULSE_TIMER_MEDIANA_N 5
#define PULSE_TIMER_RATE_N 10

struct PulseMuestraFija500Hz {
  uint16_t adc;
  uint32_t tiempoUs;
};

PulseMuestraFija500Hz pulse_timerRing[PULSE_TIMER_RING_SIZE];
volatile uint16_t pulse_timerWriteIndex = 0;
volatile uint16_t pulse_timerReadIndex = 0;
volatile uint32_t pulse_timerOverflowCount = 0;
portMUX_TYPE pulse_timerMux = portMUX_INITIALIZER_UNLOCKED;

TaskHandle_t pulse_timerTaskHandle = nullptr;
esp_timer_handle_t pulse_timerEspHandle = nullptr;
volatile bool pulse_muestreoFijoHabilitado = false;
volatile int pulse_timerUltimoRawADC = 2048;
volatile int pulse_timerUltimoRawFiltrado = 2048;

float pulse_timerMedianaBuffer[PULSE_TIMER_MEDIANA_N];
int pulse_timerMedianaIndex = 0;
int pulse_timerMedianaCount = 0;
float pulse_timerSignalSuave = 2048.0f;
float pulse_timerBaseline = 2048.0f;
float pulse_timerAC = 0.0f;
float pulse_timerAcLevel = 0.0f;

float pulse_timerP = 2048.0f;
float pulse_timerT = 2048.0f;
float pulse_timerThresh = 2048.0f;
float pulse_timerAmp = 100.0f;
bool pulse_timerPulse = false;
bool pulse_timerFirstBeat = true;
bool pulse_timerSecondBeat = false;
bool pulse_timerDetectorInicializado = false;
uint32_t pulse_timerInicioDetectorUs = 0;
uint32_t pulse_timerLastBeatUs = 0;
unsigned long pulse_timerIBI = 600UL;

float pulse_timerRateIBI[PULSE_TIMER_RATE_N];
int pulse_timerRateCount = 0;
uint16_t pulse_timerLatidosAceptados = 0;
float pulse_timerBPM = 0.0f;
bool pulse_timerBPMValido = false;
float pulse_timerDispersionIBI = 999.0f;
float pulse_timerCalidad = 0.0f;

// Estado de precision temporal y estadistica robusta del IBI.
float pulse_timerSignalAnteriorCruce = 2048.0f;
uint32_t pulse_timerTiempoAnteriorCruceUs = 0;
bool pulse_timerAnteriorCruceValido = false;
uint32_t pulse_timerUltimoCruceInterpoladoUs = 0;
float pulse_timerIBIRobustoMs = 0.0f;
int pulse_timerIBIUsadosRobustos = 0;

// Prototipos del bloque de muestreo fijo.
void pulse_inicializarMuestreoFijo500Hz();
void pulse_habilitarMuestreoFijo500Hz(bool habilitar);
void pulse_resetMuestreoFijo500Hz(float baseADC);
void pulse_procesarMuestreoFijoPendiente();
float pulse_calcularBPMMuestreoFijo(bool &ok, float &dispersion, float &calidad);
void pulse_integrarBPMMuestreoFijo();

int pulse_rawPulse = 0;
float pulse_rawSmooth = 2048.0;
float pulse_baselineADC = 2048.0;
float pulse_acSignal = 0;
float pulse_fastSignal = 0;
float pulse_slowSignal = 0;
float pulse_bandSignal = 0;
float pulse_ppgFiltered = 0;
float pulse_bpmFiltered = 0;
float pulse_visualPulse = 0;
float pulse_plotPulse = 2048;
float pulse_acLevel = 0;

// Promedio movil exclusivo de la presentacion grafica. Se aplica despues de
// la decimacion a 25 puntos/s, por lo que no cambia BPM, PTT ni SpO2.
#define PULSE_PROMEDIO_GRAFICA_N 5
float pulse_promedioGraficaBuffer[PULSE_PROMEDIO_GRAFICA_N];
int pulse_promedioGraficaIndex = 0;
int pulse_promedioGraficaCount = 0;

bool pulse_fingerPresent = false;
bool pulse_previousFingerPresent = false;
int pulse_fingerScore = 0;

bool pulse_sensorActivo = false;
bool pulse_previousSensorActivo = false;
bool pulse_dedoHumanoConfirmado = false;
unsigned long pulse_sensorDetectedTime = 0;

float pulse_posLevel = 1.0;
float pulse_negLevel = 1.0;
float pulse_gananciaPlot = 7.0;
float pulse_peakVisual = 35.0;

// Estado exclusivo de la PRESENTACION grafica. La fase visual es continua y
// no depende de un pico aislado, por lo que la onda no salta ni se deforma.
float pulse_faseVisualMorfologica = 0.0f;
float pulse_bpmVisualSuavizado = 75.0f;
unsigned long pulse_ultimoPasoVisualUs = 0;
float pulse_visualEstabilizacionSuave = 0.0f;

bool pulse_modoReconstruido = false;
bool pulse_previousModoReconstruido = false;

unsigned long pulse_fingerDetectedTime = 0;
bool pulse_estabilizando = false;
bool pulse_previousEstabilizando = false;

bool pulse_lecturaCongelada = false;
bool pulse_lecturaConfiable = false;

float pulse_bpmCongelado = 0;
int pulse_rawCongelado = 0;
float pulse_acCongelado = 0;

float pulse_bpmReliableBuffer[PULSE_BPM_RELIABLE_N];
int pulse_bpmReliableCount = 0;
unsigned long pulse_lastReliableStore = 0;

// =====================================================
//  MAYOR FIABILIDAD INTERNA - SENSOR DE PULSO DEL LOBULO
// =====================================================
// Igual que en temperatura, durante toda la ventana se conserva la
// lectura valida que obtiene el mayor indice de fiabilidad. El calculo
// original de BPM permanece intacto y sigue generando los candidatos.
struct ResultadoBPMPulsoFiable {
  float bpm;
  float fiabilidad;
  float ac;
  float dispersion;
  int muestras;
  unsigned long tiempoMs;
};

ResultadoBPMPulsoFiable mejorLecturaBPMPulso;
float mayorFiabilidadBPMPulso = -1.0f;
bool mejorLecturaBPMPulsoDisponible = false;
int totalLecturasBPMPulsoEvaluadas = 0;
float pulse_fiabilidadBPMSeleccionada = 0.0f;

float pulse_bpm = 0;
bool pulse_bpmValido = false;

float pulse_noiseLevel = 0.5;
float pulse_peakLevel = 12.0;
float pulse_thresholdPulse = 6.0;

bool pulse_inPeak = false;
float pulse_candidatePeak = 0;
// Envolvente actualizada SOLO con picos finalmente aceptados. Sirve para
// rechazar impulsos de movimiento que son varias veces mayores que un pulso
// fisiologico reciente sin bajar la sensibilidad ante una PPG debil.
float pulse_peakAcceptedEnvelope = 0.0f;
unsigned long pulse_candidatePeakTime = 0;
unsigned long pulse_lastAcceptedPeakTime = 0;
unsigned long pulse_candidatePeakTimeUs = 0;
unsigned long pulse_lastAcceptedPeakTimeUs = 0;
unsigned long pulse_lastGoodIBI = 0;
int pulse_stableIBICount = 0;

// CONFIRMACION DE TAQUICARDIA ALTA:
// La regla de 10 picos se aplica UNICAMENTE a candidatos > 120 BPM.
// Para 120 BPM o menos no se agrega este bloqueo adicional.
const float PULSE_BPM_UMBRAL_CONFIRMACION_ALTA = 120.0f;
const uint8_t PULSE_MIN_PICOS_CONSECUTIVOS_BPM_ALTO = 10;
uint8_t pulse_picosConsecutivosValidos = 0;
float pulse_bpmAltoReferencia = 0.0f;
// Una vez que se observaron 10 picos altos consecutivos durante ESTA medicion,
// se conserva la confirmacion hasta reiniciar la medicion. Asi un pico normal
// posterior no borra la evidencia de una taquicardia alta realmente sostenida.
bool pulse_bpmAltoConfirmadoDuranteMedicion = false;

bool pulse_tieneMinimoPicosConsecutivos() {
  return pulse_bpmAltoConfirmadoDuranteMedicion ||
         pulse_picosConsecutivosValidos >= PULSE_MIN_PICOS_CONSECUTIVOS_BPM_ALTO;
}

bool pulse_bpmAltoConfirmado(float bpm) {
  if (!isfinite(bpm)) return false;
  if (bpm <= PULSE_BPM_UMBRAL_CONFIRMACION_ALTA) return true;
  return pulse_tieneMinimoPicosConsecutivos();
}

// CONFIRMACION ADICIONAL PARA EL MAX30102:
// Un BPM >120 del MAX30102 tampoco puede publicarse por un pico aislado.
// Se exigen 10 intervalos consecutivos del detector interno por encima de 120,
// todos compatibles con el mismo ritmo. Los BPM <=120 no cambian.
const uint8_t MAX_MIN_PICOS_CONSECUTIVOS_BPM_ALTO = 10;

bool max_bpmAltoConfirmado10(float bpmCandidato) {
  if (!isfinite(bpmCandidato)) return false;
  if (bpmCandidato <= PULSE_BPM_UMBRAL_CONFIRMACION_ALTA) return true;
  if (max_bpmCount < MAX_MIN_PICOS_CONSECUTIVOS_BPM_ALTO) return false;

  const float tolerancia = max(10.0f, bpmCandidato * 0.12f);

  for (uint8_t k = 0; k < MAX_MIN_PICOS_CONSECUTIVOS_BPM_ALTO; k++) {
    int idx = max_bpmIndex - 1 - (int)k;
    while (idx < 0) idx += MAX_BPM_AVG_N;

    const float v = max_bpmBuffer[idx];
    if (!isfinite(v) ||
        v <= PULSE_BPM_UMBRAL_CONFIRMACION_ALTA ||
        fabsf(v - bpmCandidato) > tolerancia) {
      return false;
    }
  }

  return true;
}

bool bpmAltoGlobalConfirmado10(float bpmCandidato) {
  if (!isfinite(bpmCandidato)) return false;
  if (bpmCandidato <= PULSE_BPM_UMBRAL_CONFIRMACION_ALTA) return true;

  // Para un resultado alto basta que UNO de los dos sensores haya demostrado
  // 10 eventos altos consecutivos coherentes. Un estimador aislado no basta.
  return pulse_tieneMinimoPicosConsecutivos() ||
         max_bpmAltoConfirmado10(bpmCandidato);
}

int pulse_humanPulseScore = 0;
unsigned long pulse_lastStableHumanPulseTime = 0;

// Persistencia de intervalos cortos: permite una taquicardia real sostenida,
// pero rechaza un unico pico dicroto o artefacto que duplicaria los BPM.
unsigned long pulse_ibiCortoPendienteMs = 0;
uint8_t pulse_ibiCortoPersistencia = 0;

float pulse_bpmBuffer[PULSE_BPM_AVG_N];
int pulse_bpmIndex = 0;
int pulse_bpmCount = 0;

// =====================================================
//  GRAFICA GUIA TIPO SERIAL PLOTTER - SENAL REAL GPIO35
// =====================================================
// Esta grafica es exclusivamente visual y NO modifica BPM, IBI, PTT ni los
// filtros existentes. Sigue el concepto del codigo clasico: analogRead() se
// representa directamente como una curva temporal. La adquisicion cardiaca
// permanece a 200 Hz; para la web se toma 1 punto cada 40 ms (25 puntos/s).
// Se conservan hasta 40 s: 10 s de estabilizacion + 20 s normales + 10 s de
// extension si fuese necesaria. Asi la interfaz permite revisar la forma real.
#define PULSE_GUIA_GRAPH_HZ 25
// Tamano original conservado como referencia: 875 puntos para 35 s.
#define PULSE_GUIA_GRAPH_SIZE 220 // solo diagnostico; la interfaz principal usa pulseGraph
const uint32_t PULSE_GUIA_GRAPH_TS_US = 40000UL;
int pulseGuiaGraph[PULSE_GUIA_GRAPH_SIZE];
int pulseGuiaGraphCount = 0;
uint32_t pulseGuiaUltimoPuntoUs = 0;

void pulse_limpiarGraficaGuiaRaw() {
  pulseGuiaGraphCount = 0;
  pulseGuiaUltimoPuntoUs = 0;
  for (int i = 0; i < PULSE_GUIA_GRAPH_SIZE; i++) pulseGuiaGraph[i] = 2048;
}

void pulse_agregarGraficaGuiaRaw(uint16_t raw, uint32_t tiempoUs) {
  if (!pulse_sensorActivo || pulse_lecturaCongelada) return;
  if (raw > 4095) raw = 4095;

  if (pulseGuiaUltimoPuntoUs != 0 &&
      (uint32_t)(tiempoUs - pulseGuiaUltimoPuntoUs) < PULSE_GUIA_GRAPH_TS_US) return;
  pulseGuiaUltimoPuntoUs = tiempoUs;

  if (pulseGuiaGraphCount < PULSE_GUIA_GRAPH_SIZE) {
    pulseGuiaGraph[pulseGuiaGraphCount++] = (int)raw;
  } else {
    // Solo se desplaza si se supera la ventana maxima de 40 s.
    for (int i = 0; i < PULSE_GUIA_GRAPH_SIZE - 1; i++) pulseGuiaGraph[i] = pulseGuiaGraph[i + 1];
    pulseGuiaGraph[PULSE_GUIA_GRAPH_SIZE - 1] = (int)raw;
  }
}

unsigned long pulse_tiempoGraficaGuiaMs() {
  if (pulseGuiaGraphCount <= 1) return 0UL;
  unsigned long estimado = (unsigned long)(pulseGuiaGraphCount - 1) * 1000UL / PULSE_GUIA_GRAPH_HZ;
  // Limite original: 35000UL. Se amplia a 40 s por los 10 s previos de estabilizacion.
  if (estimado > 40000UL) estimado = 40000UL;
  return estimado;
}

// Estado auxiliar de la ventana adicional. No sustituye ninguna bandera
// original; solamente desplaza 10 s el momento en que se aceptan muestras.
bool pulse_extensionExtraDesbloqueada = false;

unsigned long pulse_tiempoEstabilizacionTotalMs() {
  // AJUSTE ADITIVO SOLICITADO: la espera previa total visible y funcional
  // es exactamente de 10 s. La linea original permanece debajo como referencia
  // historica, pero este retorno tiene prioridad para no sumar 2.2 s + 10 s.
  return PULSE_ESTABILIZACION_ADICIONAL_MS;
  return PULSE_STABILIZE_TIME_MS + PULSE_ESTABILIZACION_ADICIONAL_MS;
}

unsigned long pulse_limiteBaseConEstabilizacionExtraMs() {
  return PULSE_FREEZE_TIME_MS + PULSE_ESTABILIZACION_ADICIONAL_MS;
}

unsigned long pulse_limiteTotalConEstabilizacionExtraMs() {
  return pulse_limiteBaseConEstabilizacionExtraMs() +
         (extensionPulsoActiva ? TIEMPO_EXTENSION_ESTABILIDAD_MS : 0UL);
}

bool pulse_enEstabilizacionAdicionalActiva() {
  if (!pulse_sensorActivo || pulse_lecturaCongelada || pulse_fingerDetectedTime == 0) return false;
  return (millis() - pulse_fingerDetectedTime) < pulse_tiempoEstabilizacionTotalMs();
}

uint8_t pulse_segundosEstabilizacionRestantes() {
  if (!pulse_enEstabilizacionAdicionalActiva()) return 0;
  unsigned long transcurrido = millis() - pulse_fingerDetectedTime;
  unsigned long limite = pulse_tiempoEstabilizacionTotalMs();
  return (uint8_t)((limite - transcurrido + 999UL) / 1000UL);
}



// =====================================================
//  FILTRO ROBUSTO DE DETECCION PARA EL SENSOR DEL LOBULO
// =====================================================
// Cadena adicional: Hampel de 5 muestras + paso alto suave de 0.25 Hz
// + dos etapas paso bajo cercanas a 5.5 Hz. Conserva el rango tecnico
// amplio y reduce deriva, ruido y picos de movimiento.
#define PULSE_DETECT_MEDIAN_N 5
#define PULSE_IBI_ROBUST_N 12
float pulse_detectMedianBuffer[PULSE_DETECT_MEDIAN_N];
int pulse_detectMedianIndex = 0;
int pulse_detectMedianCount = 0;
float pulse_detectEntradaAnterior = 0.0f;
float pulse_detectHPAnterior = 0.0f;
float pulse_detectLP1 = 0.0f;
float pulse_detectLP2 = 0.0f;
float pulse_ibiRobustBuffer[PULSE_IBI_ROBUST_N];
int pulse_ibiRobustCount = 0;
int pulse_ibiRobustIndex = 0;
float pulse_plotAnteriorRobusto = 2048.0f;

float pulse_medianaDeteccionLocal(float datos[], int cantidad) {
  if (cantidad <= 0) return 0.0f;
  float copia[PULSE_DETECT_MEDIAN_N];
  for (int i = 0; i < cantidad; i++) copia[i] = datos[i];
  for (int i = 0; i < cantidad - 1; i++) {
    for (int j = i + 1; j < cantidad; j++) {
      if (copia[j] < copia[i]) {
        float temporal = copia[i];
        copia[i] = copia[j];
        copia[j] = temporal;
      }
    }
  }
  if ((cantidad % 2) == 0) return 0.5f * (copia[cantidad / 2 - 1] + copia[cantidad / 2]);
  return copia[cantidad / 2];
}

void pulse_resetFiltroDeteccionRobusto() {
  pulse_detectMedianIndex = 0;
  pulse_detectMedianCount = 0;
  pulse_detectEntradaAnterior = 0.0f;
  pulse_detectHPAnterior = 0.0f;
  pulse_detectLP1 = 0.0f;
  pulse_detectLP2 = 0.0f;
  pulse_plotAnteriorRobusto = 2048.0f;
  for (int i = 0; i < PULSE_DETECT_MEDIAN_N; i++) pulse_detectMedianBuffer[i] = 0.0f;
}

void pulse_resetIBIRobusto() {
  pulse_ibiRobustCount = 0;
  pulse_ibiRobustIndex = 0;
  for (int i = 0; i < PULSE_IBI_ROBUST_N; i++) pulse_ibiRobustBuffer[i] = 0.0f;
}

float pulse_filtrarBPMOrejaRobusto(float entrada) {
  if (!isfinite(entrada)) return pulse_detectLP2;

  pulse_detectMedianBuffer[pulse_detectMedianIndex] = entrada;
  pulse_detectMedianIndex++;
  if (pulse_detectMedianIndex >= PULSE_DETECT_MEDIAN_N) pulse_detectMedianIndex = 0;
  if (pulse_detectMedianCount < PULSE_DETECT_MEDIAN_N) pulse_detectMedianCount++;

  float temporal[PULSE_DETECT_MEDIAN_N];
  float desviaciones[PULSE_DETECT_MEDIAN_N];
  for (int i = 0; i < pulse_detectMedianCount; i++) temporal[i] = pulse_detectMedianBuffer[i];
  float mediana = pulse_medianaDeteccionLocal(temporal, pulse_detectMedianCount);
  for (int i = 0; i < pulse_detectMedianCount; i++) desviaciones[i] = fabsf(pulse_detectMedianBuffer[i] - mediana);
  float mad = pulse_medianaDeteccionLocal(desviaciones, pulse_detectMedianCount);

  float limite = 5.0f;
  if (3.0f * mad > limite) limite = 3.0f * mad;
  float entradaHampel = entrada;
  if (pulse_detectMedianCount >= 3 && fabsf(entrada - mediana) > limite) entradaHampel = mediana;

  // REVISION BPM 2026-09-10:
  // Banda cardiaca 0.5-5 Hz, usada habitualmente en PPG para reducir deriva,
  // respiracion y ruido de alta frecuencia. Se mantiene el Hampel anterior.
  // Fs = 100 Hz. HP_ALPHA corresponde aproximadamente a fc = 0.5 Hz.
  const float HP_ALPHA = 0.96907f;
  float salidaHP = HP_ALPHA * (pulse_detectHPAnterior + entradaHampel - pulse_detectEntradaAnterior);
  pulse_detectEntradaAnterior = entradaHampel;
  pulse_detectHPAnterior = salidaHP;

  // Dos polos paso bajo aproximadamente a 5 Hz.
  const float LP_ALPHA = 0.26960f;
  pulse_detectLP1 += LP_ALPHA * (salidaHP - pulse_detectLP1);
  pulse_detectLP2 += LP_ALPHA * (pulse_detectLP1 - pulse_detectLP2);
  return pulse_detectLP2;
}

void pulse_guardarIBIRobusto(unsigned long ibiMs) {
  if (ibiMs < IBI_SENSOR_MIN_MS || ibiMs > IBI_SENSOR_MAX_MS) return;
  pulse_ibiRobustBuffer[pulse_ibiRobustIndex] = (float)ibiMs;
  pulse_ibiRobustIndex++;
  if (pulse_ibiRobustIndex >= PULSE_IBI_ROBUST_N) pulse_ibiRobustIndex = 0;
  if (pulse_ibiRobustCount < PULSE_IBI_ROBUST_N) pulse_ibiRobustCount++;
}

float pulse_calcularBPMDesdeIBIRobusto(bool &ok, float &dispersionIBI) {
  ok = false;
  dispersionIBI = 999.0f;

  // No se publica un BPM a partir de 2-3 intervalos. Cinco IBI permiten
  // distinguir mejor un ritmo persistente de un doble pico aislado.
  if (pulse_ibiRobustCount < 5) return 0.0f;

  float valores[PULSE_IBI_ROBUST_N];
  float desviaciones[PULSE_IBI_ROBUST_N];
  for (int i = 0; i < pulse_ibiRobustCount; i++) {
    valores[i] = pulse_ibiRobustBuffer[i];
  }

  for (int i = 0; i < pulse_ibiRobustCount - 1; i++) {
    for (int j = i + 1; j < pulse_ibiRobustCount; j++) {
      if (valores[j] < valores[i]) {
        float t = valores[i]; valores[i] = valores[j]; valores[j] = t;
      }
    }
  }

  float mediana = (pulse_ibiRobustCount % 2 == 0) ?
    0.5f * (valores[pulse_ibiRobustCount / 2 - 1] +
            valores[pulse_ibiRobustCount / 2]) :
    valores[pulse_ibiRobustCount / 2];

  if (mediana < (float)IBI_SENSOR_MIN_MS || mediana > (float)IBI_SENSOR_MAX_MS)
    return 0.0f;

  for (int i = 0; i < pulse_ibiRobustCount; i++)
    desviaciones[i] = fabsf(pulse_ibiRobustBuffer[i] - mediana);

  for (int i = 0; i < pulse_ibiRobustCount - 1; i++) {
    for (int j = i + 1; j < pulse_ibiRobustCount; j++) {
      if (desviaciones[j] < desviaciones[i]) {
        float t = desviaciones[i]; desviaciones[i] = desviaciones[j]; desviaciones[j] = t;
      }
    }
  }

  float mad = (pulse_ibiRobustCount % 2 == 0) ?
    0.5f * (desviaciones[pulse_ibiRobustCount / 2 - 1] +
            desviaciones[pulse_ibiRobustCount / 2]) :
    desviaciones[pulse_ibiRobustCount / 2];

  // Para el resultado final se usa una ventana RR mas estricta que la
  // version anterior. La tolerancia combina MAD con un limite relativo del
  // 22 %, suficiente para variacion fisiologica sin aceptar un pico aislado.
  float toleranciaMAD = max(45.0f, 2.8f * 1.4826f * mad);
  float toleranciaRel = max(45.0f, mediana * 0.22f);
  float tolerancia = min(toleranciaMAD, toleranciaRel);

  double suma = 0.0;
  int usados = 0;
  for (int i = 0; i < pulse_ibiRobustCount; i++) {
    float ibi = pulse_ibiRobustBuffer[i];
    if (fabsf(ibi - mediana) <= tolerancia) {
      suma += (double)ibi;
      usados++;
    }
  }

  if (usados < 5) return 0.0f;
  float ibiPromedio = (float)(suma / (double)usados);

  double cuadrados = 0.0;
  for (int i = 0; i < pulse_ibiRobustCount; i++) {
    float ibi = pulse_ibiRobustBuffer[i];
    if (fabsf(ibi - mediana) <= tolerancia) {
      float d = ibi - ibiPromedio;
      cuadrados += (double)d * (double)d;
    }
  }
  dispersionIBI = sqrtf((float)(cuadrados / (double)usados));

  // Para reposo se exige dispersion baja. Un cambio real de ritmo puede entrar
  // cuando los nuevos IBI se repiten y pasan a dominar la mediana.
  float limiteDispersion = max(50.0f, ibiPromedio * 0.10f);
  if (dispersionIBI > limiteDispersion) return 0.0f;

  float bpm = 60000.0f / ibiPromedio;
  if (bpm < BPM_SENSOR_MIN || bpm > BPM_SENSOR_MAX) return 0.0f;

  ok = true;
  return bpm;
}

void pulse_resetPromedioGrafica() {
  pulse_promedioGraficaIndex = 0;
  pulse_promedioGraficaCount = 0;
  for (int i = 0; i < PULSE_PROMEDIO_GRAFICA_N; i++) {
    pulse_promedioGraficaBuffer[i] = 2048.0f;
  }
}

float pulse_promediarPuntoGrafica(float valor) {
  if (!isfinite(valor)) valor = 2048.0f;

  pulse_promedioGraficaBuffer[pulse_promedioGraficaIndex] = valor;
  pulse_promedioGraficaIndex++;
  if (pulse_promedioGraficaIndex >= PULSE_PROMEDIO_GRAFICA_N) {
    pulse_promedioGraficaIndex = 0;
  }
  if (pulse_promedioGraficaCount < PULSE_PROMEDIO_GRAFICA_N) {
    pulse_promedioGraficaCount++;
  }

  if (pulse_promedioGraficaCount < PULSE_PROMEDIO_GRAFICA_N) {
    float sumaInicial = 0.0f;
    for (int i = 0; i < pulse_promedioGraficaCount; i++) sumaInicial += pulse_promedioGraficaBuffer[i];
    return sumaInicial / max(1, pulse_promedioGraficaCount);
  }

  // Savitzky-Golay de 5 puntos: [-3, 12, 17, 12, -3] / 35.
  // Conserva mejor el pico sistolico y la onda dicrota que un promedio movil.
  const float pesos[PULSE_PROMEDIO_GRAFICA_N] = {-3.0f, 12.0f, 17.0f, 12.0f, -3.0f};
  float filtrado = 0.0f;
  for (int i = 0; i < PULSE_PROMEDIO_GRAFICA_N; i++) {
    int indiceCronologico = (pulse_promedioGraficaIndex + i) % PULSE_PROMEDIO_GRAFICA_N;
    filtrado += pesos[i] * pulse_promedioGraficaBuffer[indiceCronologico];
  }
  filtrado /= 35.0f;
  if (filtrado < 700.0f) filtrado = 700.0f;
  if (filtrado > 3400.0f) filtrado = 3400.0f;
  return filtrado;
}

float pulse_estabilizarPuntoGrafica(float objetivo) {
  if (!isfinite(objetivo)) objetivo = 2048.0f;

  // Limita saltos de movimiento sin redondear en exceso el ascenso sistolico.
  // A 25 puntos/s, este ajuste conserva mejor la forma real del pulso.
  float delta = objetivo - pulse_plotAnteriorRobusto;
  if (delta > 190.0f) delta = 190.0f;
  if (delta < -190.0f) delta = -190.0f;
  pulse_plotAnteriorRobusto += 0.72f * delta;

  if (pulse_plotAnteriorRobusto < 700.0f) pulse_plotAnteriorRobusto = 700.0f;
  if (pulse_plotAnteriorRobusto > 3400.0f) pulse_plotAnteriorRobusto = 3400.0f;
  return pulse_plotAnteriorRobusto;
}


// =====================================================
//   FILTRADO ADICIONAL NO DESTRUCTIVO PARA EL LOBULO
// =====================================================
// El bloque original de filtrado permanece completo. Esta etapa se ejecuta
// despues de pulse_ppgFiltered y se usa solamente para limpiar la grafica
// real. No altera los picos originales empleados en el calculo de PTT.
const bool PULSE_MOSTRAR_PPG_REAL_MEJORADA = true;
#define PULSE_MEDIANA_VISUAL_N 5
float pulse_medianaVisualBuffer[PULSE_MEDIANA_VISUAL_N];
int pulse_medianaVisualIndex = 0;
int pulse_medianaVisualCount = 0;
float pulse_biquadX1 = 0.0f;
float pulse_biquadX2 = 0.0f;
float pulse_biquadY1 = 0.0f;
float pulse_biquadY2 = 0.0f;
float pulse_baselineVisualMejorada = 0.0f;
float pulse_ppgVisualMejorada = 0.0f;
bool pulse_filtroVisualInicializado = false;
bool pulse_filtroVisualEsperandoEntradaRobusta = false;

// Estados del paso banda Butterworth de cuarto orden, implementado como
// dos secciones biquad SOS. Fs = 100 Hz; banda util aproximada 0.5-8 Hz.
float pulse_visualSOS1Z1 = 0.0f;
float pulse_visualSOS1Z2 = 0.0f;
float pulse_visualSOS2Z1 = 0.0f;
float pulse_visualSOS2Z2 = 0.0f;

// Orientacion automatica para que el pico sistolico se dibuje hacia arriba,
// independientemente de la polaridad electrica del sensor analogico.
float pulse_envolventePosVisual = 1.0f;
float pulse_envolventeNegVisual = 1.0f;
int8_t pulse_polaridadVisual = 1;
uint16_t pulse_polaridadVisualPersistencia = 0;
float pulse_amplitudMediaVisual = 8.0f;

float pulse_medianaLocal(float datos[], int cantidad) {
  if (cantidad <= 0) return 0.0f;
  float copia[PULSE_MEDIANA_VISUAL_N];
  for (int i = 0; i < cantidad; i++) copia[i] = datos[i];
  for (int i = 0; i < cantidad - 1; i++) {
    for (int j = i + 1; j < cantidad; j++) {
      if (copia[j] < copia[i]) {
        float auxiliar = copia[i];
        copia[i] = copia[j];
        copia[j] = auxiliar;
      }
    }
  }
  if ((cantidad % 2) == 0) return 0.5f * (copia[cantidad / 2 - 1] + copia[cantidad / 2]);
  return copia[cantidad / 2];
}

void pulse_resetFiltroSenalMejorada() {
  pulse_filtroVisualInicializado = false;
  pulse_filtroVisualEsperandoEntradaRobusta = false;
  pulse_medianaVisualIndex = 0;
  pulse_medianaVisualCount = 0;
  pulse_biquadX1 = 0.0f;
  pulse_biquadX2 = 0.0f;
  pulse_biquadY1 = 0.0f;
  pulse_biquadY2 = 0.0f;
  pulse_baselineVisualMejorada = 0.0f;
  pulse_ppgVisualMejorada = 0.0f;

  pulse_visualSOS1Z1 = 0.0f;
  pulse_visualSOS1Z2 = 0.0f;
  pulse_visualSOS2Z1 = 0.0f;
  pulse_visualSOS2Z2 = 0.0f;
  pulse_envolventePosVisual = 1.0f;
  pulse_envolventeNegVisual = 1.0f;
  pulse_polaridadVisual = 1;
  pulse_polaridadVisualPersistencia = 0;
  pulse_amplitudMediaVisual = 8.0f;

  for (int i = 0; i < PULSE_MEDIANA_VISUAL_N; i++) pulse_medianaVisualBuffer[i] = 0.0f;
}

float pulse_filtrarSenalOrejaMejorada(float entrada) {
  if (!isfinite(entrada)) return pulse_ppgVisualMejorada;

  if (!pulse_filtroVisualInicializado) {
    for (int i = 0; i < PULSE_MEDIANA_VISUAL_N; i++) {
      pulse_medianaVisualBuffer[i] = entrada;
    }
    pulse_medianaVisualIndex = 0;
    pulse_medianaVisualCount = PULSE_MEDIANA_VISUAL_N;
    pulse_visualSOS1Z1 = 0.0f;
    pulse_visualSOS1Z2 = 0.0f;
    pulse_visualSOS2Z1 = 0.0f;
    pulse_visualSOS2Z2 = 0.0f;
    pulse_baselineVisualMejorada = 0.0f;
    pulse_ppgVisualMejorada = 0.0f;
    pulse_envolventePosVisual = 1.0f;
    pulse_envolventeNegVisual = 1.0f;
    pulse_polaridadVisual = 1;
    pulse_polaridadVisualPersistencia = 0;
    pulse_amplitudMediaVisual = 8.0f;
    pulse_filtroVisualInicializado = true;
    return 0.0f;
  }

  // 1) Hampel/Winsor robusto: elimina impulsos aislados, pero no reemplaza
  // completamente la subida sistolica; solo limita el exceso del artefacto.
  pulse_medianaVisualBuffer[pulse_medianaVisualIndex] = entrada;
  pulse_medianaVisualIndex++;
  if (pulse_medianaVisualIndex >= PULSE_MEDIANA_VISUAL_N) pulse_medianaVisualIndex = 0;
  if (pulse_medianaVisualCount < PULSE_MEDIANA_VISUAL_N) pulse_medianaVisualCount++;

  float datosOrdenables[PULSE_MEDIANA_VISUAL_N];
  float desviaciones[PULSE_MEDIANA_VISUAL_N];
  for (int i = 0; i < pulse_medianaVisualCount; i++) {
    datosOrdenables[i] = pulse_medianaVisualBuffer[i];
  }

  float mediana = pulse_medianaLocal(datosOrdenables, pulse_medianaVisualCount);
  for (int i = 0; i < pulse_medianaVisualCount; i++) {
    desviaciones[i] = fabsf(pulse_medianaVisualBuffer[i] - mediana);
  }

  float mad = pulse_medianaLocal(desviaciones, pulse_medianaVisualCount);
  float sigmaRobusta = 1.4826f * mad;
  float limiteHampel = max(6.0f, 4.5f * sigmaRobusta);
  float entradaRobusta = entrada;
  if (entradaRobusta > mediana + limiteHampel) entradaRobusta = mediana + limiteHampel;
  if (entradaRobusta < mediana - limiteHampel) entradaRobusta = mediana - limiteHampel;

  // 2) Paso banda Butterworth de cuarto orden (dos SOS), Fs = 100 Hz.
  // Banda ajustada a 0.5-5.5 Hz: conserva la morfologia PPG y elimina mas
  // ruido de alta frecuencia que la banda visual anterior de 0.5-8 Hz.
  // Coeficientes originales conservados como referencia:
  // SOS1 = {0.04125354, 0.08250707, 0.04125354, -1.36587334, 0.53692605}
  // SOS2 = {1.0, -2.0, 1.0, -1.95618713, 0.95726758}
  const float SOS1_B0 = 0.02008337f;
  const float SOS1_B1 = 0.04016673f;
  const float SOS1_B2 = 0.02008337f;
  const float SOS1_A1 = -1.58450561f;
  const float SOS1_A2 = 0.66935187f;

  const float SOS2_B0 = 1.00000000f;
  const float SOS2_B1 = -2.00000000f;
  const float SOS2_B2 = 1.00000000f;
  const float SOS2_A1 = -1.95703934f;
  const float SOS2_A2 = 0.95816799f;

  float salidaSOS1 = SOS1_B0 * entradaRobusta + pulse_visualSOS1Z1;
  pulse_visualSOS1Z1 = SOS1_B1 * entradaRobusta - SOS1_A1 * salidaSOS1 + pulse_visualSOS1Z2;
  pulse_visualSOS1Z2 = SOS1_B2 * entradaRobusta - SOS1_A2 * salidaSOS1;

  float salidaSOS2 = SOS2_B0 * salidaSOS1 + pulse_visualSOS2Z1;
  pulse_visualSOS2Z1 = SOS2_B1 * salidaSOS1 - SOS2_A1 * salidaSOS2 + pulse_visualSOS2Z2;
  pulse_visualSOS2Z2 = SOS2_B2 * salidaSOS1 - SOS2_A2 * salidaSOS2;

  // 3) Orientacion automatica. Se requiere persistencia para evitar que la
  // grafica se invierta por un solo movimiento o por la onda dicrota.
  float positivo = max(0.0f, salidaSOS2);
  float negativo = max(0.0f, -salidaSOS2);

  if (positivo > pulse_envolventePosVisual) {
    pulse_envolventePosVisual += 0.10f * (positivo - pulse_envolventePosVisual);
  } else {
    pulse_envolventePosVisual += 0.004f * (positivo - pulse_envolventePosVisual);
  }

  if (negativo > pulse_envolventeNegVisual) {
    pulse_envolventeNegVisual += 0.10f * (negativo - pulse_envolventeNegVisual);
  } else {
    pulse_envolventeNegVisual += 0.004f * (negativo - pulse_envolventeNegVisual);
  }

  int8_t polaridadCandidata = pulse_polaridadVisual;
  if (pulse_envolventeNegVisual > pulse_envolventePosVisual * 1.18f) polaridadCandidata = -1;
  else if (pulse_envolventePosVisual > pulse_envolventeNegVisual * 1.18f) polaridadCandidata = 1;

  if (polaridadCandidata != pulse_polaridadVisual) {
    if (pulse_polaridadVisualPersistencia < 1000) pulse_polaridadVisualPersistencia++;
    if (pulse_polaridadVisualPersistencia >= 55) {
      pulse_polaridadVisual = polaridadCandidata;
      pulse_polaridadVisualPersistencia = 0;
      pulse_ppgVisualMejorada = 0.0f;
      pulse_plotAnteriorRobusto = 2048.0f;
    }
  } else {
    pulse_polaridadVisualPersistencia = 0;
  }

  float salidaOrientada = salidaSOS2 * (float)pulse_polaridadVisual;

  // 4) Suavizado final corto. No reconstruye ni inventa pulsos: la curva
  // sigue procediendo de la señal analogica real del lobulo.
  pulse_ppgVisualMejorada += 0.38f * (salidaOrientada - pulse_ppgVisualMejorada);
  pulse_amplitudMediaVisual += 0.025f * (fabsf(pulse_ppgVisualMejorada) - pulse_amplitudMediaVisual);

  return pulse_ppgVisualMejorada;
}

// =====================================================
//       POSTFILTRO ROBUSTO DEL BPM DEL LOBULO
// =====================================================
// El detector original de picos e IBI sigue trabajando sin cambios. Este
// bloque toma solamente los BPM ya aceptados, elimina saltos aislados con
// mediana/MAD y exige persistencia antes de aceptar una variacion grande.
#define PULSE_BPM_POST_N 9
float pulse_bpmPostBuffer[PULSE_BPM_POST_N];
int pulse_bpmPostCount = 0;
int pulse_bpmPostIndex = 0;
float pulse_bpmMejorado = 0.0f;
bool pulse_bpmMejoradoValido = false;
unsigned long pulse_ultimoPicoPostProcesado = 0;
float pulse_bpmSaltoPendiente = 0.0f;
uint8_t pulse_bpmSaltoPersistencia = 0;

float pulse_medianaBPMPost() {
  if (pulse_bpmPostCount <= 0) return 0.0f;
  float copia[PULSE_BPM_POST_N];
  for (int i = 0; i < pulse_bpmPostCount; i++) copia[i] = pulse_bpmPostBuffer[i];
  for (int i = 0; i < pulse_bpmPostCount - 1; i++) {
    for (int j = i + 1; j < pulse_bpmPostCount; j++) {
      if (copia[j] < copia[i]) {
        float auxiliar = copia[i];
        copia[i] = copia[j];
        copia[j] = auxiliar;
      }
    }
  }
  if ((pulse_bpmPostCount % 2) == 0) {
    return 0.5f * (copia[pulse_bpmPostCount / 2 - 1] + copia[pulse_bpmPostCount / 2]);
  }
  return copia[pulse_bpmPostCount / 2];
}

void pulse_resetFiltroBPMMejorado() {
  pulse_bpmPostCount = 0;
  pulse_bpmPostIndex = 0;
  pulse_bpmMejorado = 0.0f;
  pulse_bpmMejoradoValido = false;
  pulse_ultimoPicoPostProcesado = 0;
  pulse_bpmSaltoPendiente = 0.0f;
  pulse_bpmSaltoPersistencia = 0;
  for (int i = 0; i < PULSE_BPM_POST_N; i++) pulse_bpmPostBuffer[i] = 0.0f;
}

void pulse_actualizarBPMMejorado() {
  if (!pulse_bpmValido || pulse_bpm < BPM_SENSOR_MIN || pulse_bpm > BPM_SENSOR_MAX) return;
  if (pulse_lastAcceptedPeakTime == 0) return;
  if (pulse_lastAcceptedPeakTime == pulse_ultimoPicoPostProcesado) return;
  pulse_ultimoPicoPostProcesado = pulse_lastAcceptedPeakTime;

  float candidato = pulse_bpm;

  if (pulse_bpmMejoradoValido) {
    float limiteSalto = max(16.0f, pulse_bpmMejorado * 0.18f);
    if (fabsf(candidato - pulse_bpmMejorado) > limiteSalto) {
      if (pulse_bpmSaltoPersistencia == 0 || fabsf(candidato - pulse_bpmSaltoPendiente) <= 6.0f) {
        pulse_bpmSaltoPendiente = candidato;
        if (pulse_bpmSaltoPersistencia < 5) pulse_bpmSaltoPersistencia++;
      } else {
        pulse_bpmSaltoPendiente = candidato;
        pulse_bpmSaltoPersistencia = 1;
      }

      // Un cambio grande debe repetirse cuatro veces para evitar que un
      // unico artefacto desplace el BPM final.
      if (pulse_bpmSaltoPersistencia < 4) return;
      candidato = pulse_bpmSaltoPendiente;
    } else {
      pulse_bpmSaltoPendiente = 0.0f;
      pulse_bpmSaltoPersistencia = 0;
    }
  }

  pulse_bpmPostBuffer[pulse_bpmPostIndex] = candidato;
  pulse_bpmPostIndex++;
  if (pulse_bpmPostIndex >= PULSE_BPM_POST_N) pulse_bpmPostIndex = 0;
  if (pulse_bpmPostCount < PULSE_BPM_POST_N) pulse_bpmPostCount++;

  float mediana = pulse_medianaBPMPost();
  float desviaciones[PULSE_BPM_POST_N];
  for (int i = 0; i < pulse_bpmPostCount; i++) desviaciones[i] = fabsf(pulse_bpmPostBuffer[i] - mediana);

  for (int i = 0; i < pulse_bpmPostCount - 1; i++) {
    for (int j = i + 1; j < pulse_bpmPostCount; j++) {
      if (desviaciones[j] < desviaciones[i]) {
        float auxiliar = desviaciones[i];
        desviaciones[i] = desviaciones[j];
        desviaciones[j] = auxiliar;
      }
    }
  }

  float mad = desviaciones[pulse_bpmPostCount / 2];
  float tolerancia = max(5.0f, 2.8f * mad);
  float suma = 0.0f;
  int cantidad = 0;
  for (int i = 0; i < pulse_bpmPostCount; i++) {
    if (fabsf(pulse_bpmPostBuffer[i] - mediana) <= tolerancia) {
      suma += pulse_bpmPostBuffer[i];
      cantidad++;
    }
  }

  float robusto = (cantidad > 0) ? (suma / (float)cantidad) : mediana;
  if (robusto < BPM_SENSOR_MIN || robusto > BPM_SENSOR_MAX) return;

  if (!pulse_bpmMejoradoValido) pulse_bpmMejorado = robusto;
  else {
    float diferencia = fabsf(robusto - pulse_bpmMejorado);
    float alpha = 0.22f;
    if (diferencia <= 4.0f) alpha = 0.14f;
    else if (diferencia >= 12.0f) alpha = 0.32f;
    pulse_bpmMejorado += alpha * (robusto - pulse_bpmMejorado);
  }

  // Segunda etapa: limita el cambio visible por latido. Un cambio grande
  // recibe una respuesta mas rapida solo si fue confirmado repetidamente.
  pulse_bpmMejorado = pulse_aplicarSuavizadoSalidaBPM(pulse_bpmMejorado);

  pulse_bpmMejoradoValido = (pulse_bpmPostCount >= 3 &&
                             pulse_bpmMejorado >= BPM_SENSOR_MIN &&
                             pulse_bpmMejorado <= BPM_SENSOR_MAX);
  if (pulse_bpmMejoradoValido) {
    pulse_bpm = pulse_bpmMejorado;
    pulse_bpmValido = true;
  }
}

// =====================================================
//    RESPALDO DE BPM POR AUTOCORRELACION DE LA PPG
// =====================================================
// Se guardan los ultimos segundos de la misma senal ya filtrada por el
// bloque original. No se cambian sus coeficientes. La autocorrelacion
// solo se consulta al congelar cuando faltaron picos confiables.
#define PULSE_AUTOCORR_BUFFER_SIZE 800 // 8 s a 100 Hz: suficiente y usa menos RAM
float pulse_autocorrBuffer[PULSE_AUTOCORR_BUFFER_SIZE];
int pulse_autocorrIndex = 0;
int pulse_autocorrCount = 0;
float pulse_bpmAutocorrelacion = 0.0f;
bool pulse_bpmAutocorrelacionValido = false;
float pulse_autocorrCalidad = 0.0f;

// Variables exclusivas de presentacion. Eliminan el transitorio inicial
// de la grafica sin modificar la senal usada para calcular BPM.
bool pulse_graficaLimpiaTrasEstabilizacion = false;
bool pulse_graficaLimpiaTrasPrimerBPM = false;
float pulse_visualBaseline = 0.0f;
float pulse_visualSuavizado2 = 0.0f;

void pulse_resetAutocorrelacion() {
  pulse_autocorrIndex = 0;
  pulse_autocorrCount = 0;
  pulse_bpmAutocorrelacion = 0.0f;
  pulse_bpmAutocorrelacionValido = false;
  pulse_autocorrCalidad = 0.0f;
  for (int i = 0; i < PULSE_AUTOCORR_BUFFER_SIZE; i++) pulse_autocorrBuffer[i] = 0.0f;
}

void pulse_guardarMuestraAutocorrelacion(float muestra) {
  if (!pulse_sensorActivo || pulse_lecturaCongelada || pulse_estabilizando) return;
  if (!isfinite(muestra)) return;

  if (muestra > 1200.0f) muestra = 1200.0f;
  if (muestra < -1200.0f) muestra = -1200.0f;

  pulse_autocorrBuffer[pulse_autocorrIndex] = muestra;
  pulse_autocorrIndex++;
  if (pulse_autocorrIndex >= PULSE_AUTOCORR_BUFFER_SIZE) pulse_autocorrIndex = 0;
  if (pulse_autocorrCount < PULSE_AUTOCORR_BUFFER_SIZE) pulse_autocorrCount++;
}


double pulse_correlacionAutocorrLag(int lag, double media, int inicioCircular, int n) {
  if (lag <= 0 || lag >= n) return -1.0;

  double num = 0.0, ea = 0.0, eb = 0.0;
  // Se toma una de cada dos muestras en el calculo pesado. La señal sigue
  // adquiriendose a 100 Hz, pero se reduce casi a la mitad el costo de CPU.
  for (int i = lag; i < n; i += 2) {
    double a = pulse_autocorrBuffer[(inicioCircular + i) % PULSE_AUTOCORR_BUFFER_SIZE] - media;
    double b = pulse_autocorrBuffer[(inicioCircular + i - lag) % PULSE_AUTOCORR_BUFFER_SIZE] - media;
    num += a * b;
    ea += a * a;
    eb += b * b;
  }

  if (ea <= 0.0 || eb <= 0.0) return -1.0;
  return num / sqrt(ea * eb);
}

float pulse_corregirArmonicoConReferencia(float bpm, float referencia, bool &corregido) {
  corregido = false;
  if (!isfinite(bpm) || !isfinite(referencia) ||
      bpm < BPM_SENSOR_MIN || bpm > BPM_SENSOR_MAX ||
      referencia < BPM_SENSOR_MIN || referencia > BPM_SENSOR_MAX) {
    return bpm;
  }

  float mejor = bpm;
  float errorOriginal = fabsf(bpm - referencia);
  float mejorError = errorOriginal;

  const float candidatos[4] = { bpm * 0.5f, bpm / 3.0f, bpm * 2.0f, bpm };
  for (int i = 0; i < 4; i++) {
    float c = candidatos[i];
    if (c < BPM_SENSOR_MIN || c > BPM_SENSOR_MAX) continue;
    float e = fabsf(c - referencia);
    if (e < mejorError) {
      mejorError = e;
      mejor = c;
    }
  }

  float tolerancia = max(10.0f, referencia * 0.12f);
  if (mejor != bpm && mejorError <= tolerancia &&
      mejorError + 6.0f < errorOriginal) {
    corregido = true;
    return mejor;
  }

  return bpm;
}

float pulse_calcularBPMAutocorrelacion(bool &ok) {
  ok = false;
  pulse_autocorrCalidad = 0.0f;
  if (pulse_autocorrCount < 500) return 0.0f;

  int n = pulse_autocorrCount;
  int inicioCircular =
    (pulse_autocorrCount < PULSE_AUTOCORR_BUFFER_SIZE) ? 0 : pulse_autocorrIndex;

  double media = 0.0;
  for (int i = 0; i < n; i++)
    media += pulse_autocorrBuffer[(inicioCircular + i) % PULSE_AUTOCORR_BUFFER_SIZE];
  media /= (double)n;

  // Busqueda independiente del MAX30102. El lobulo debe poder contradecir al
  // MAX cuando este ultimo cuenta una incisura/dicrota como otro latido.
  const float BPM_AUTO_MIN = 35.0f;
  const float BPM_AUTO_MAX = 200.0f;
  int lagMin = (int)floorf((PULSE_FS * 60.0f) / BPM_AUTO_MAX);
  int lagMax = (int)ceilf((PULSE_FS * 60.0f) / BPM_AUTO_MIN);
  if (lagMin < 2) lagMin = 2;
  if (lagMax >= n - 2) lagMax = n - 3;

  double mejorCorr = -1.0;
  int mejorLag = 0;

  // Se exige un maximo local, no cualquier punto alto de la autocorrelacion.
  for (int lag = lagMin + 1; lag < lagMax; lag++) {
    double c = pulse_correlacionAutocorrLag(lag, media, inicioCircular, n);
    double cm = pulse_correlacionAutocorrLag(lag - 1, media, inicioCircular, n);
    double cp = pulse_correlacionAutocorrLag(lag + 1, media, inicioCircular, n);
    if (c >= cm && c >= cp && c > mejorCorr) {
      mejorCorr = c;
      mejorLag = lag;
    }
  }

  if (mejorLag <= 0 || mejorCorr < 0.34) return 0.0f;

  // Si los IBI robustos ya forman un ritmo estable, se prefiere el maximo de
  // autocorrelacion compatible con ese periodo. Esto evita elegir T/2.
  bool ibiOK = false;
  float dispersionIBI = 999.0f;
  float bpmIBI = pulse_calcularBPMDesdeIBIRobusto(ibiOK, dispersionIBI);
  if (ibiOK) {
    int lagRef = (int)roundf((PULSE_FS * 60.0f) / bpmIBI);
    int margen = max(2, (int)roundf((float)lagRef * 0.12f));
    int desde = max(lagMin + 1, lagRef - margen);
    int hasta = min(lagMax - 1, lagRef + margen);

    double mejorCerca = -1.0;
    int mejorLagCerca = 0;
    for (int lag = desde; lag <= hasta; lag++) {
      double c = pulse_correlacionAutocorrLag(lag, media, inicioCircular, n);
      if (c > mejorCerca) {
        mejorCerca = c;
        mejorLagCerca = lag;
      }
    }

    if (mejorLagCerca > 0 && mejorCerca >= mejorCorr * 0.72) {
      mejorLag = mejorLagCerca;
      mejorCorr = mejorCerca;
    }
  }

  // Interpolacion parabolica para no limitar el periodo a muestras enteras.
  double c0 = pulse_correlacionAutocorrLag(mejorLag, media, inicioCircular, n);
  double cm = pulse_correlacionAutocorrLag(mejorLag - 1, media, inicioCircular, n);
  double cp = pulse_correlacionAutocorrLag(mejorLag + 1, media, inicioCircular, n);
  float lagRefinado = (float)mejorLag;

  double denom = cm - 2.0 * c0 + cp;
  if (cm > -0.5 && cp > -0.5 && fabs(denom) > 1e-9) {
    double delta = 0.5 * (cm - cp) / denom;
    if (delta > 0.5) delta = 0.5;
    if (delta < -0.5) delta = -0.5;
    lagRefinado += (float)delta;
  }

  float bpm = (PULSE_FS * 60.0f) / lagRefinado;
  if (bpm < BPM_SENSOR_MIN || bpm > BPM_SENSOR_MAX) return 0.0f;

  pulse_bpmAutocorrelacion = bpm;
  pulse_bpmAutocorrelacionValido = true;
  pulse_autocorrCalidad = (float)max(0.0, min(1.0, mejorCorr));
  ok = true;
  return bpm;
}


float pulse_calcularBPMAutocorrelacionRelajada(bool &ok, float &correlacionFinal) {
  float bpm = pulse_calcularBPMAutocorrelacion(ok);
  correlacionFinal = pulse_autocorrCalidad;
  return bpm;
}


// =====================================================
//      IMPLEMENTACION DEL MUESTREO FIJO DE 200 Hz
// =====================================================
float pulse_timerMedianaLocal() {
  if (pulse_timerMedianaCount <= 0) return pulse_timerSignalSuave;
  float copia[PULSE_TIMER_MEDIANA_N];
  for (int i = 0; i < pulse_timerMedianaCount; i++) copia[i] = pulse_timerMedianaBuffer[i];
  for (int i = 0; i < pulse_timerMedianaCount - 1; i++) {
    for (int j = i + 1; j < pulse_timerMedianaCount; j++) {
      if (copia[j] < copia[i]) {
        float t = copia[i]; copia[i] = copia[j]; copia[j] = t;
      }
    }
  }
  if ((pulse_timerMedianaCount % 2) == 0) {
    return 0.5f * (copia[pulse_timerMedianaCount / 2 - 1] + copia[pulse_timerMedianaCount / 2]);
  }
  return copia[pulse_timerMedianaCount / 2];
}

float pulse_timerPromedioIBI() {
  if (pulse_timerRateCount <= 0) return 0.0f;
  float suma = 0.0f;
  for (int i = 0; i < pulse_timerRateCount; i++) suma += pulse_timerRateIBI[i];
  return suma / (float)pulse_timerRateCount;
}

float pulse_timerMedianaIBI() {
  if (pulse_timerRateCount <= 0) return 0.0f;
  float copia[PULSE_TIMER_RATE_N];
  for (int i = 0; i < pulse_timerRateCount; i++) copia[i] = pulse_timerRateIBI[i];
  for (int i = 0; i < pulse_timerRateCount - 1; i++) {
    for (int j = i + 1; j < pulse_timerRateCount; j++) {
      if (copia[j] < copia[i]) { float t = copia[i]; copia[i] = copia[j]; copia[j] = t; }
    }
  }
  if ((pulse_timerRateCount % 2) == 0) {
    return 0.5f * (copia[pulse_timerRateCount / 2 - 1] + copia[pulse_timerRateCount / 2]);
  }
  return copia[pulse_timerRateCount / 2];
}


// =====================================================
//  DETECTOR PBA INDEPENDIENTE PARA EL LOBULO (200 Hz)
// =====================================================
// Inspirado en el enfoque PBA usado por Maxim/SparkFun en pulsioximetria:
// 1) se elimina el nivel DC (aqui reutilizando pulse_timerAC),
// 2) se siguen maximo positivo y minimo negativo de cada ciclo,
// 3) el latido se marca en el cruce ascendente por cero,
// 4) se valida amplitud pico-a-pico y distancia entre latidos,
// 5) el BPM sale de IBI robustos, no de un unico pulso.
// Es un detector adicional EXCLUSIVO del sensor analogico del lobulo.
// No modifica filtros, tiempos ni algoritmos de MAX30102, SpO2, MLX90614,
// HX711 o HC-SR04.
#define PULSE_PBA_IBI_N 10
#define PULSE_PBA_AMP_N 8
const uint8_t PULSE_PBA_MIN_IBI_VALIDOS = 5;
const float PULSE_PBA_CV_MAX = 0.11f;
const float PULSE_PBA_FRACCION_MIN = 0.70f;

float pulse_pbaIBI[PULSE_PBA_IBI_N];
int pulse_pbaIBICount = 0;
int pulse_pbaIBIIndex = 0;
float pulse_pbaAmpHist[PULSE_PBA_AMP_N];
int pulse_pbaAmpCount = 0;
int pulse_pbaAmpIndex = 0;
float pulse_pbaACAnterior = 0.0f;
uint32_t pulse_pbaTiempoAnteriorUs = 0;
bool pulse_pbaAnteriorValido = false;
float pulse_pbaMaxPos = 0.0f;
float pulse_pbaMinNeg = 0.0f;
uint32_t pulse_pbaUltimoLatidoUs = 0;
float pulse_pbaBPM = 0.0f;
float pulse_pbaCV = 999.0f;
float pulse_pbaCalidad = 0.0f;
bool pulse_pbaValido = false;

float pulse_pbaMediana(float datos[], int n) {
  if (n <= 0) return 0.0f;
  float copia[PULSE_PBA_IBI_N];
  for (int i = 0; i < n; i++) copia[i] = datos[i];
  for (int i = 0; i < n - 1; i++) {
    for (int j = i + 1; j < n; j++) {
      if (copia[j] < copia[i]) { float t = copia[i]; copia[i] = copia[j]; copia[j] = t; }
    }
  }
  if ((n % 2) == 0) return 0.5f * (copia[n / 2 - 1] + copia[n / 2]);
  return copia[n / 2];
}

float pulse_pbaMedianaAmp() {
  if (pulse_pbaAmpCount <= 0) return 0.0f;
  float copia[PULSE_PBA_AMP_N];
  for (int i = 0; i < pulse_pbaAmpCount; i++) copia[i] = pulse_pbaAmpHist[i];
  for (int i = 0; i < pulse_pbaAmpCount - 1; i++) {
    for (int j = i + 1; j < pulse_pbaAmpCount; j++) {
      if (copia[j] < copia[i]) { float t = copia[i]; copia[i] = copia[j]; copia[j] = t; }
    }
  }
  if ((pulse_pbaAmpCount % 2) == 0)
    return 0.5f * (copia[pulse_pbaAmpCount / 2 - 1] + copia[pulse_pbaAmpCount / 2]);
  return copia[pulse_pbaAmpCount / 2];
}

void pulse_pbaReset() {
  pulse_pbaIBICount = 0;
  pulse_pbaIBIIndex = 0;
  pulse_pbaAmpCount = 0;
  pulse_pbaAmpIndex = 0;
  pulse_pbaACAnterior = 0.0f;
  pulse_pbaTiempoAnteriorUs = 0;
  pulse_pbaAnteriorValido = false;
  pulse_pbaMaxPos = 0.0f;
  pulse_pbaMinNeg = 0.0f;
  pulse_pbaUltimoLatidoUs = 0;
  pulse_pbaBPM = 0.0f;
  pulse_pbaCV = 999.0f;
  pulse_pbaCalidad = 0.0f;
  pulse_pbaValido = false;
  for (int i = 0; i < PULSE_PBA_IBI_N; i++) pulse_pbaIBI[i] = 0.0f;
  for (int i = 0; i < PULSE_PBA_AMP_N; i++) pulse_pbaAmpHist[i] = 0.0f;
}

void pulse_pbaGuardarAmplitud(float amplitud) {
  if (!isfinite(amplitud) || amplitud < PULSE_TIMER_AMPLITUD_MIN ||
      amplitud > PULSE_TIMER_AMPLITUD_MAX) return;
  pulse_pbaAmpHist[pulse_pbaAmpIndex] = amplitud;
  pulse_pbaAmpIndex++;
  if (pulse_pbaAmpIndex >= PULSE_PBA_AMP_N) pulse_pbaAmpIndex = 0;
  if (pulse_pbaAmpCount < PULSE_PBA_AMP_N) pulse_pbaAmpCount++;
}

bool pulse_pbaAmplitudValida(float amplitud) {
  if (!isfinite(amplitud) || amplitud < PULSE_TIMER_AMPLITUD_MIN ||
      amplitud > PULSE_TIMER_AMPLITUD_MAX) return false;
  if (pulse_timerAcLevel < PULSE_TIMER_AC_MIN) return false;
  if (pulse_pbaAmpCount < 3) return amplitud <= 650.0f;

  float referencia = pulse_pbaMedianaAmp();
  if (referencia <= 0.0f) return true;
  float minimo = max(PULSE_TIMER_AMPLITUD_MIN, referencia * 0.42f);
  float maximo = min(PULSE_TIMER_AMPLITUD_MAX, referencia * 2.20f);
  return amplitud >= minimo && amplitud <= maximo;
}

bool pulse_pbaIBICompatible(float ibiMs) {
  if (ibiMs < (float)IBI_SENSOR_MIN_MS || ibiMs > (float)IBI_SENSOR_MAX_MS) return false;
  if (pulse_pbaIBICount < 3) return true;
  float referencia = pulse_pbaMediana(pulse_pbaIBI, pulse_pbaIBICount);
  if (referencia <= 0.0f) return true;
  float razon = ibiMs / referencia;
  // Dicrota/doble conteo o latido perdido.
  if (razon >= 0.42f && razon <= 0.62f) return false;
  if (razon >= 1.65f && razon <= 2.35f) return false;
  // Durante una medicion en reposo se exige continuidad temporal.
  return razon >= 0.70f && razon <= 1.35f;
}

void pulse_pbaGuardarIBI(float ibiMs) {
  if (!pulse_pbaIBICompatible(ibiMs)) return;
  pulse_pbaIBI[pulse_pbaIBIIndex] = ibiMs;
  pulse_pbaIBIIndex++;
  if (pulse_pbaIBIIndex >= PULSE_PBA_IBI_N) pulse_pbaIBIIndex = 0;
  if (pulse_pbaIBICount < PULSE_PBA_IBI_N) pulse_pbaIBICount++;
}

void pulse_pbaActualizarResultado() {
  pulse_pbaValido = false;
  pulse_pbaBPM = 0.0f;
  pulse_pbaCV = 999.0f;
  pulse_pbaCalidad = 0.0f;
  if (pulse_pbaIBICount < 3) return;

  float ordenados[PULSE_PBA_IBI_N];
  float desvAbs[PULSE_PBA_IBI_N];
  for (int i = 0; i < pulse_pbaIBICount; i++) ordenados[i] = pulse_pbaIBI[i];
  for (int i = 0; i < pulse_pbaIBICount - 1; i++) {
    for (int j = i + 1; j < pulse_pbaIBICount; j++) {
      if (ordenados[j] < ordenados[i]) { float t = ordenados[i]; ordenados[i] = ordenados[j]; ordenados[j] = t; }
    }
  }
  float mediana = (pulse_pbaIBICount % 2 == 0) ?
    0.5f * (ordenados[pulse_pbaIBICount / 2 - 1] + ordenados[pulse_pbaIBICount / 2]) :
    ordenados[pulse_pbaIBICount / 2];
  for (int i = 0; i < pulse_pbaIBICount; i++) desvAbs[i] = fabsf(pulse_pbaIBI[i] - mediana);
  for (int i = 0; i < pulse_pbaIBICount - 1; i++) {
    for (int j = i + 1; j < pulse_pbaIBICount; j++) {
      if (desvAbs[j] < desvAbs[i]) { float t = desvAbs[i]; desvAbs[i] = desvAbs[j]; desvAbs[j] = t; }
    }
  }
  float mad = (pulse_pbaIBICount % 2 == 0) ?
    0.5f * (desvAbs[pulse_pbaIBICount / 2 - 1] + desvAbs[pulse_pbaIBICount / 2]) :
    desvAbs[pulse_pbaIBICount / 2];
  float tolerancia = max(38.0f, 2.8f * mad);
  float maxRel = mediana * 0.16f;
  if (tolerancia > maxRel) tolerancia = maxRel;
  if (tolerancia < 38.0f) tolerancia = 38.0f;

  double suma = 0.0;
  int usados = 0;
  for (int i = 0; i < pulse_pbaIBICount; i++) {
    if (fabsf(pulse_pbaIBI[i] - mediana) <= tolerancia) {
      suma += pulse_pbaIBI[i];
      usados++;
    }
  }
  if (usados < 3) return;
  float ibiProm = (float)(suma / (double)usados);
  double suma2 = 0.0;
  for (int i = 0; i < pulse_pbaIBICount; i++) {
    if (fabsf(pulse_pbaIBI[i] - mediana) <= tolerancia) {
      float d = pulse_pbaIBI[i] - ibiProm;
      suma2 += (double)d * (double)d;
    }
  }
  float dispersion = sqrtf((float)(suma2 / (double)usados));
  pulse_pbaCV = (ibiProm > 0.0f) ? dispersion / ibiProm : 999.0f;
  pulse_pbaBPM = (ibiProm > 0.0f) ? 60000.0f / ibiProm : 0.0f;
  float fraccion = (float)usados / (float)pulse_pbaIBICount;

  float factorCV = 1.0f - min(1.0f, pulse_pbaCV / PULSE_PBA_CV_MAX);
  float factorN = min(1.0f, (float)usados / 7.0f);
  float factorFraccion = max(0.0f, min(1.0f, (fraccion - 0.55f) / 0.45f));
  float factorAmp = min(1.0f, (float)pulse_pbaAmpCount / 5.0f);
  pulse_pbaCalidad = 0.48f * factorCV + 0.24f * factorN +
                     0.18f * factorFraccion + 0.10f * factorAmp;

  pulse_pbaValido =
    pulse_pbaIBICount >= PULSE_PBA_MIN_IBI_VALIDOS &&
    usados >= 4 &&
    fraccion >= PULSE_PBA_FRACCION_MIN &&
    pulse_pbaCV <= PULSE_PBA_CV_MAX &&
    pulse_pbaBPM >= BPM_SENSOR_MIN && pulse_pbaBPM <= BPM_SENSOR_MAX &&
    pulse_pbaCalidad >= 0.58f;
}

void pulse_pbaProcesarMuestra(float ac, uint32_t tiempoUs) {
  if (!isfinite(ac)) return;

  if (!pulse_pbaAnteriorValido) {
    pulse_pbaACAnterior = ac;
    pulse_pbaTiempoAnteriorUs = tiempoUs;
    pulse_pbaAnteriorValido = true;
    pulse_pbaMaxPos = max(0.0f, ac);
    pulse_pbaMinNeg = min(0.0f, ac);
    return;
  }

  if (ac > pulse_pbaMaxPos) pulse_pbaMaxPos = ac;
  if (ac < pulse_pbaMinNeg) pulse_pbaMinNeg = ac;

  // Cruce ascendente por cero: punto temporal estable del ciclo PPG.
  if (pulse_pbaACAnterior < 0.0f && ac >= 0.0f) {
    float ampCiclo = pulse_pbaMaxPos - pulse_pbaMinNeg;
    uint32_t cruceUs = tiempoUs;
    float den = ac - pulse_pbaACAnterior;
    if (fabsf(den) > 0.0001f) {
      float f = (-pulse_pbaACAnterior) / den;
      if (f < 0.0f) f = 0.0f;
      if (f > 1.0f) f = 1.0f;
      uint32_t dt = (uint32_t)(tiempoUs - pulse_pbaTiempoAnteriorUs);
      cruceUs = pulse_pbaTiempoAnteriorUs + (uint32_t)roundf(f * (float)dt);
    }

    bool ampOK = pulse_pbaAmplitudValida(ampCiclo);
    if (ampOK) {
      if (pulse_pbaUltimoLatidoUs > 0) {
        float ibiMs = (float)(uint32_t)(cruceUs - pulse_pbaUltimoLatidoUs) / 1000.0f;
        // Refractario adaptativo similar al concepto 3/5 del IBI usado en
        // detectores clasicos: evita que la onda dicrota sea otro latido.
        float ibiRef = (pulse_pbaIBICount > 0) ? pulse_pbaMediana(pulse_pbaIBI, pulse_pbaIBICount) : 600.0f;
        float refractario = max((float)IBI_SENSOR_MIN_MS, ibiRef * 0.56f);
        if (ibiMs >= refractario && pulse_pbaIBICompatible(ibiMs)) {
          pulse_pbaGuardarIBI(ibiMs);
          pulse_pbaGuardarAmplitud(ampCiclo);
          pulse_pbaUltimoLatidoUs = cruceUs;
          pulse_pbaActualizarResultado();
        } else if (pulse_pbaIBICount >= 3 && ibiRef > 0.0f &&
                   ibiMs > ibiRef * 1.55f) {
          // Si se perdio un ciclo por movimiento, no inventamos un IBI ni lo
          // dividimos por dos: solamente reanclamos el tiempo al cruce real
          // actual para que el siguiente latido pueda volver a ser evaluado.
          pulse_pbaUltimoLatidoUs = cruceUs;
        }
      } else {
        pulse_pbaUltimoLatidoUs = cruceUs;
        pulse_pbaGuardarAmplitud(ampCiclo);
      }
    }

    // Empieza un nuevo ciclo.
    pulse_pbaMaxPos = max(0.0f, ac);
    pulse_pbaMinNeg = 0.0f;
  }

  pulse_pbaACAnterior = ac;
  pulse_pbaTiempoAnteriorUs = tiempoUs;

  if (pulse_pbaUltimoLatidoUs > 0 &&
      (uint32_t)(tiempoUs - pulse_pbaUltimoLatidoUs) > 3500000UL) {
    // Reinicia solo la referencia temporal; conserva el historial reciente
    // para que una interrupcion corta no destruya toda la estimacion.
    pulse_pbaUltimoLatidoUs = 0;
    pulse_pbaAnteriorValido = false;
    pulse_pbaValido = false;
  }
}

float pulse_pbaCalcularBPM(bool &ok, float &calidad, float &cv) {
  pulse_pbaActualizarResultado();
  ok = pulse_pbaValido;
  calidad = pulse_pbaCalidad;
  cv = pulse_pbaCV;
  return ok ? pulse_pbaBPM : 0.0f;
}

// Consenso de varios estimadores del MISMO lobulo. La idea es semejante a
// un pulsioximetro: no confiar en un unico intervalo, sino en repeticion y
// concordancia entre detectores de la misma PPG.
float pulse_calcularBPMConsensoOximetro(bool &ok, float &calidadFinal) {
  ok = false;
  calidadFinal = 0.0f;

  float valores[3];
  float pesos[3];
  int n = 0;

  bool timerOK = false;
  float timerDisp = 999.0f, timerQ = 0.0f;
  float timerBPM = pulse_calcularBPMMuestreoFijo(timerOK, timerDisp, timerQ);
  if (timerOK) {
    valores[n] = timerBPM;
    pesos[n] = 0.70f + 0.60f * timerQ;
    n++;
  }

  bool pbaOK = false;
  float pbaQ = 0.0f, pbaCv = 999.0f;
  float pbaBPM = pulse_pbaCalcularBPM(pbaOK, pbaQ, pbaCv);
  if (pbaOK) {
    valores[n] = pbaBPM;
    pesos[n] = 0.75f + 0.65f * pbaQ;
    n++;
  }

  bool ibiOK = false;
  float ibiDisp = 999.0f;
  float ibiBPM = pulse_calcularBPMDesdeIBIRobusto(ibiOK, ibiDisp);
  if (ibiOK) {
    float ibiMs = 60000.0f / ibiBPM;
    float cvIbi = (ibiMs > 0.0f) ? ibiDisp / ibiMs : 1.0f;
    float qIbi = max(0.0f, min(1.0f, 1.0f - cvIbi / 0.16f));
    valores[n] = ibiBPM;
    pesos[n] = 0.55f + 0.45f * qIbi;
    n++;
  }

  if (n <= 0) return 0.0f;
  if (n == 1) {
    if (pesos[0] < 0.95f) return 0.0f;
    ok = true;
    calidadFinal = min(1.0f, pesos[0] / 1.35f);
    return valores[0];
  }

  float orden[3];
  for (int i = 0; i < n; i++) orden[i] = valores[i];
  for (int i = 0; i < n - 1; i++) for (int j = i + 1; j < n; j++)
    if (orden[j] < orden[i]) { float t = orden[i]; orden[i] = orden[j]; orden[j] = t; }
  float centro = (n == 2) ? 0.5f * (orden[0] + orden[1]) : orden[1];

  // Si solo hay dos estimadores y discrepan demasiado, se exige una ventaja
  // de calidad clara; de lo contrario se espera mas evidencia.
  if (n == 2 && fabsf(valores[0] - valores[1]) > max(8.0f, centro * 0.09f)) {
    int mejor = (pesos[1] > pesos[0]) ? 1 : 0;
    int otro = 1 - mejor;
    if (pesos[mejor] - pesos[otro] < 0.18f) return 0.0f;
    ok = true;
    calidadFinal = min(1.0f, pesos[mejor] / 1.40f);
    return valores[mejor];
  }

  float tolerancia = max(6.0f, centro * 0.075f);
  double suma = 0.0, sumaPesos = 0.0;
  int usados = 0;
  for (int i = 0; i < n; i++) {
    if (fabsf(valores[i] - centro) <= tolerancia) {
      suma += (double)valores[i] * (double)pesos[i];
      sumaPesos += pesos[i];
      usados++;
    }
  }
  if (usados < 2 || sumaPesos <= 0.0) return 0.0f;

  float resultado = (float)(suma / sumaPesos);
  if (resultado < BPM_SENSOR_MIN || resultado > BPM_SENSOR_MAX) return 0.0f;
  ok = true;
  calidadFinal = min(1.0f, (float)usados / 3.0f * 0.45f + min(1.0f, (float)sumaPesos / 3.0f) * 0.55f);
  return resultado;
}

bool pulse_timerEstadisticaIBIRobusta(float &ibiCentral, float &dispersion, int &usados) {
  ibiCentral = 0.0f;
  dispersion = 999.0f;
  usados = 0;
  if (pulse_timerRateCount <= 0) return false;

  float ordenados[PULSE_TIMER_RATE_N];
  float desviaciones[PULSE_TIMER_RATE_N];
  int n = pulse_timerRateCount;

  for (int i = 0; i < n; i++) ordenados[i] = pulse_timerRateIBI[i];
  for (int i = 0; i < n - 1; i++) {
    for (int j = i + 1; j < n; j++) {
      if (ordenados[j] < ordenados[i]) {
        float t = ordenados[i];
        ordenados[i] = ordenados[j];
        ordenados[j] = t;
      }
    }
  }

  float mediana = (n % 2 == 0) ?
    0.5f * (ordenados[n / 2 - 1] + ordenados[n / 2]) :
    ordenados[n / 2];

  if (mediana < (float)IBI_SENSOR_MIN_MS || mediana > (float)IBI_SENSOR_MAX_MS) return false;

  for (int i = 0; i < n; i++) desviaciones[i] = fabsf(pulse_timerRateIBI[i] - mediana);
  for (int i = 0; i < n - 1; i++) {
    for (int j = i + 1; j < n; j++) {
      if (desviaciones[j] < desviaciones[i]) {
        float t = desviaciones[i];
        desviaciones[i] = desviaciones[j];
        desviaciones[j] = t;
      }
    }
  }

  float mad = (n % 2 == 0) ?
    0.5f * (desviaciones[n / 2 - 1] + desviaciones[n / 2]) :
    desviaciones[n / 2];

  // Ventana robusta: al menos 45 ms, se adapta al MAD, pero no permite
  // que un artefacto grande ensanche indefinidamente la ventana.
  float tolerancia = max(PULSE_TIMER_TOLERANCIA_IBI_MIN_MS, 3.0f * mad);
  float toleranciaRelativa = mediana * PULSE_TIMER_TOLERANCIA_IBI_REL;
  if (tolerancia > toleranciaRelativa) tolerancia = toleranciaRelativa;
  if (tolerancia > PULSE_TIMER_TOLERANCIA_IBI_MAX_MS) tolerancia = PULSE_TIMER_TOLERANCIA_IBI_MAX_MS;
  if (tolerancia < PULSE_TIMER_TOLERANCIA_IBI_MIN_MS) tolerancia = PULSE_TIMER_TOLERANCIA_IBI_MIN_MS;

  double suma = 0.0;
  for (int i = 0; i < n; i++) {
    if (fabsf(pulse_timerRateIBI[i] - mediana) <= tolerancia) {
      suma += pulse_timerRateIBI[i];
      usados++;
    }
  }
  if (usados <= 0) return false;

  ibiCentral = (float)(suma / (double)usados);
  double cuadrados = 0.0;
  for (int i = 0; i < n; i++) {
    if (fabsf(pulse_timerRateIBI[i] - mediana) <= tolerancia) {
      float d = pulse_timerRateIBI[i] - ibiCentral;
      cuadrados += (double)d * (double)d;
    }
  }
  dispersion = sqrtf((float)(cuadrados / (double)usados));
  return isfinite(ibiCentral) && ibiCentral > 0.0f;
}


void pulse_timerActualizarCalidad() {
  pulse_timerDispersionIBI = 999.0f;
  pulse_timerCalidad = 0.0f;
  pulse_timerIBIRobustoMs = 0.0f;
  pulse_timerIBIUsadosRobustos = 0;
  pulse_timerBPMValido = false;
  if (pulse_timerRateCount <= 0) return;

  float ibiRobusto = 0.0f;
  float dispersionRobusta = 999.0f;
  int usados = 0;
  if (!pulse_timerEstadisticaIBIRobusta(ibiRobusto, dispersionRobusta, usados)) return;

  pulse_timerIBIRobustoMs = ibiRobusto;
  pulse_timerIBIUsadosRobustos = usados;
  pulse_timerDispersionIBI = dispersionRobusta;
  pulse_timerBPM = 60000.0f / ibiRobusto;

  float cv = dispersionRobusta / ibiRobusto;
  float fraccionConsistente = (pulse_timerRateCount > 0) ?
    (float)usados / (float)pulse_timerRateCount : 0.0f;

  float factorRitmo = 1.0f - (cv / PULSE_TIMER_CV_MAX_CONFIABLE);
  if (factorRitmo < 0.0f) factorRitmo = 0.0f;
  if (factorRitmo > 1.0f) factorRitmo = 1.0f;

  float factorLatidos = (float)usados / 6.0f;
  if (factorLatidos > 1.0f) factorLatidos = 1.0f;

  float factorConsistencia = (fraccionConsistente - 0.50f) / 0.50f;
  if (factorConsistencia < 0.0f) factorConsistencia = 0.0f;
  if (factorConsistencia > 1.0f) factorConsistencia = 1.0f;

  float factorSenal = (pulse_timerAcLevel - PULSE_TIMER_AC_MIN) / 12.0f;
  if (factorSenal < 0.0f) factorSenal = 0.0f;
  if (factorSenal > 1.0f) factorSenal = 1.0f;

  pulse_timerCalidad =
    0.45f * factorRitmo +
    0.25f * factorLatidos +
    0.20f * factorConsistencia +
    0.10f * factorSenal;

  pulse_timerBPMValido =
    pulse_timerLatidosAceptados >= PULSE_TIMER_MIN_LATIDOS_VALIDOS &&
    usados >= PULSE_TIMER_MIN_IBI_ROBUSTOS &&
    fraccionConsistente >= PULSE_TIMER_FRACCION_MIN_CONSISTENTE &&
    pulse_timerBPM >= BPM_SENSOR_MIN && pulse_timerBPM <= BPM_SENSOR_MAX &&
    cv <= PULSE_TIMER_CV_MAX_CONFIABLE &&
    pulse_timerAcLevel >= PULSE_TIMER_AC_MIN;
}

bool pulse_timerCorregirYValidarIBI(unsigned long ibiEntradaMs, unsigned long &ibiSalidaMs) {
  // Se conserva el nombre de la funcion por compatibilidad, pero la nueva
  // revision ya NO inventa un IBI intermedio. Un intervalo anomalo se rechaza
  // y se espera el siguiente pulso real.
  ibiSalidaMs = ibiEntradaMs;
  if (ibiEntradaMs < IBI_SENSOR_MIN_MS || ibiEntradaMs > IBI_SENSOR_MAX_MS) return false;
  if (pulse_timerRateCount < 3) return true;

  float referencia = pulse_timerMedianaIBI();
  if (referencia < (float)IBI_SENSOR_MIN_MS || referencia > (float)IBI_SENSOR_MAX_MS) return true;

  float razon = (float)ibiEntradaMs / referencia;

  // Rechazo explicito de la onda dicrota / doble deteccion y de un latido
  // perdido. No se divide por dos el intervalo largo porque eso agregaria
  // un dato que no fue realmente medido.
  if (razon >= 0.42f && razon <= 0.60f) return false;
  if (razon >= 1.72f && razon <= 2.28f) return false;

  float tolerancia = referencia * PULSE_TIMER_TOLERANCIA_IBI_REL;
  if (tolerancia < 70.0f) tolerancia = 70.0f;
  if (tolerancia > PULSE_TIMER_TOLERANCIA_IBI_MAX_MS) tolerancia = PULSE_TIMER_TOLERANCIA_IBI_MAX_MS;

  if (fabsf((float)ibiEntradaMs - referencia) > tolerancia) return false;
  return true;
}

void pulse_timerGuardarIBI(unsigned long ibiMs) {
  if (ibiMs < IBI_SENSOR_MIN_MS || ibiMs > IBI_SENSOR_MAX_MS) return;

  if (pulse_timerRateCount < PULSE_TIMER_RATE_N) {
    pulse_timerRateIBI[pulse_timerRateCount++] = (float)ibiMs;
  } else {
    for (int i = 0; i < PULSE_TIMER_RATE_N - 1; i++) pulse_timerRateIBI[i] = pulse_timerRateIBI[i + 1];
    pulse_timerRateIBI[PULSE_TIMER_RATE_N - 1] = (float)ibiMs;
  }

  // El BPM ya no sale del promedio simple de todos los intervalos. Se calcula
  // desde el conjunto de IBI consistente alrededor de la mediana (MAD).
  pulse_timerActualizarCalidad();
}

void pulse_timerResetDetectorInterno(float baseADC) {
  if (!isfinite(baseADC) || baseADC < 80.0f || baseADC > 4020.0f) baseADC = 2048.0f;

  pulse_timerMedianaIndex = 0;
  pulse_timerMedianaCount = 0;
  for (int i = 0; i < PULSE_TIMER_MEDIANA_N; i++) pulse_timerMedianaBuffer[i] = baseADC;

  pulse_timerSignalSuave = baseADC;
  pulse_timerBaseline = baseADC;
  pulse_timerAC = 0.0f;
  pulse_timerAcLevel = 0.0f;
  pulse_timerP = baseADC;
  pulse_timerT = baseADC;
  pulse_timerThresh = baseADC;
  pulse_timerAmp = 100.0f;
  pulse_timerPulse = false;
  pulse_timerFirstBeat = true;
  pulse_timerSecondBeat = false;
  pulse_timerDetectorInicializado = false;
  pulse_timerInicioDetectorUs = 0;
  pulse_timerLastBeatUs = 0;
  pulse_timerIBI = 600UL;
  pulse_timerRateCount = 0;
  pulse_timerLatidosAceptados = 0;
  pulse_timerBPM = 0.0f;
  pulse_timerBPMValido = false;
  pulse_timerDispersionIBI = 999.0f;
  pulse_timerCalidad = 0.0f;
  pulse_timerSignalAnteriorCruce = baseADC;
  pulse_timerTiempoAnteriorCruceUs = 0;
  pulse_timerAnteriorCruceValido = false;
  pulse_timerUltimoCruceInterpoladoUs = 0;
  pulse_timerIBIRobustoMs = 0.0f;
  pulse_timerIBIUsadosRobustos = 0;
  for (int i = 0; i < PULSE_TIMER_RATE_N; i++) pulse_timerRateIBI[i] = 0.0f;
  pulse_pbaReset();

  pulse_timerUltimoRawFiltrado = (int)baseADC;
}

void pulse_resetMuestreoFijo500Hz(float baseADC) {
  portENTER_CRITICAL(&pulse_timerMux);
  pulse_timerWriteIndex = 0;
  pulse_timerReadIndex = 0;
  pulse_timerOverflowCount = 0;
  portEXIT_CRITICAL(&pulse_timerMux);
  pulse_timerResetDetectorInterno(baseADC);
}

void pulse_habilitarMuestreoFijo500Hz(bool habilitar) {
  pulse_muestreoFijoHabilitado = PULSE_USAR_MUESTREO_FIJO_500HZ && habilitar;
  if (!pulse_muestreoFijoHabilitado) {
    // No se destruye el resultado calculado; solo se detiene la adquisicion.
    return;
  }
  portENTER_CRITICAL(&pulse_timerMux);
  pulse_timerWriteIndex = 0;
  pulse_timerReadIndex = 0;
  portEXIT_CRITICAL(&pulse_timerMux);
}

void pulse_timerCallback500Hz(void *arg) {
  if (!pulse_muestreoFijoHabilitado || pulse_timerTaskHandle == nullptr) return;
  xTaskNotifyGive(pulse_timerTaskHandle);
}

void pulse_tareaMuestreoFijo500Hz(void *parametro) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (!pulse_muestreoFijoHabilitado) continue;

    int lectura = analogRead(PULSE_PIN);
    uint32_t tiempoUs = micros();
    if (lectura < 0) lectura = 0;
    if (lectura > 4095) lectura = 4095;
    pulse_timerUltimoRawADC = lectura;

    portENTER_CRITICAL(&pulse_timerMux);
    uint16_t siguiente = (uint16_t)((pulse_timerWriteIndex + 1U) & PULSE_TIMER_RING_MASK);
    if (siguiente == pulse_timerReadIndex) {
      pulse_timerReadIndex = (uint16_t)((pulse_timerReadIndex + 1U) & PULSE_TIMER_RING_MASK);
      pulse_timerOverflowCount++;
    }
    pulse_timerRing[pulse_timerWriteIndex].adc = (uint16_t)lectura;
    pulse_timerRing[pulse_timerWriteIndex].tiempoUs = tiempoUs;
    pulse_timerWriteIndex = siguiente;
    portEXIT_CRITICAL(&pulse_timerMux);
  }
}

void pulse_inicializarMuestreoFijo500Hz() {
  if (!PULSE_USAR_MUESTREO_FIJO_500HZ) return;
  if (pulse_timerTaskHandle != nullptr && pulse_timerEspHandle != nullptr) return;

  BaseType_t tareaOK = xTaskCreatePinnedToCore(
    pulse_tareaMuestreoFijo500Hz,
    "Pulso500Hz",
    4096,
    nullptr,
    5,
    &pulse_timerTaskHandle,
    1
  );

  if (tareaOK != pdPASS || pulse_timerTaskHandle == nullptr) {
    Serial.println("ADVERTENCIA: no se pudo crear la tarea de muestreo fijo del lobulo.");
    pulse_timerTaskHandle = nullptr;
    return;
  }

  esp_timer_create_args_t argumentosTimer = {};
  argumentosTimer.callback = &pulse_timerCallback500Hz;
  argumentosTimer.arg = nullptr;
  argumentosTimer.dispatch_method = ESP_TIMER_TASK;
  argumentosTimer.name = "Pulso500Hz";

  esp_err_t errorCrear = esp_timer_create(&argumentosTimer, &pulse_timerEspHandle);
  if (errorCrear != ESP_OK || pulse_timerEspHandle == nullptr) {
    Serial.println("ADVERTENCIA: no se pudo crear esp_timer para el sensor del lobulo.");
    return;
  }

  esp_err_t errorInicio = esp_timer_start_periodic(pulse_timerEspHandle, PULSE_MUESTREO_FIJO_PERIODO_US);
  if (errorInicio == ESP_OK) {
    Serial.println("Muestreo fijo del lobulo preparado: 200 Hz (una muestra cada 5 ms).");
  } else {
    Serial.println("ADVERTENCIA: esp_timer del lobulo no pudo iniciar.");
  }
}

bool pulse_timerExtraerMuestra(PulseMuestraFija500Hz &muestra) {
  bool disponible = false;
  portENTER_CRITICAL(&pulse_timerMux);
  if (pulse_timerReadIndex != pulse_timerWriteIndex) {
    muestra = pulse_timerRing[pulse_timerReadIndex];
    pulse_timerReadIndex = (uint16_t)((pulse_timerReadIndex + 1U) & PULSE_TIMER_RING_MASK);
    disponible = true;
  }
  portEXIT_CRITICAL(&pulse_timerMux);
  return disponible;
}

void pulse_timerProcesarMuestra(uint16_t raw, uint32_t tiempoUs) {
  if (raw < 80 || raw > 4020) {
    pulse_timerBPMValido = false;
    return;
  }

  pulse_timerMedianaBuffer[pulse_timerMedianaIndex] = (float)raw;
  pulse_timerMedianaIndex++;
  if (pulse_timerMedianaIndex >= PULSE_TIMER_MEDIANA_N) pulse_timerMedianaIndex = 0;
  if (pulse_timerMedianaCount < PULSE_TIMER_MEDIANA_N) pulse_timerMedianaCount++;

  float mediana = pulse_timerMedianaLocal();

  if (!pulse_timerDetectorInicializado) {
    pulse_timerSignalSuave = mediana;
    pulse_timerBaseline = mediana;
    pulse_timerP = mediana;
    pulse_timerT = mediana;
    pulse_timerThresh = mediana;
    pulse_timerInicioDetectorUs = tiempoUs;
    pulse_timerDetectorInicializado = true;
    pulse_timerUltimoRawFiltrado = (int)mediana;
    return;
  }

  // Suavizado corto a 200 Hz. El detector clasico sigue trabajando sobre
  // una señal en unidades ADC absolutas, pero sin impulsos de una sola muestra.
  pulse_timerSignalSuave += 0.32f * (mediana - pulse_timerSignalSuave);
  pulse_timerBaseline += 0.0018f * (pulse_timerSignalSuave - pulse_timerBaseline);
  pulse_timerAC = pulse_timerSignalSuave - pulse_timerBaseline;
  float absAC = fabsf(pulse_timerAC);
  if (absAC > pulse_timerAcLevel) pulse_timerAcLevel += 0.10f * (absAC - pulse_timerAcLevel);
  else pulse_timerAcLevel += 0.0025f * (absAC - pulse_timerAcLevel);

  pulse_timerUltimoRawFiltrado = (int)roundf(pulse_timerSignalSuave);
  float SignalTimer = pulse_timerSignalSuave;

  // Se conserva la muestra anterior para estimar el instante real de cruce
  // entre dos muestras de 5 ms. Esto reduce la cuantizacion temporal del IBI
  // sin aumentar la frecuencia de muestreo ni tocar los filtros existentes.
  float SignalTimerAnterior = pulse_timerSignalAnteriorCruce;
  uint32_t tiempoTimerAnteriorUs = pulse_timerTiempoAnteriorCruceUs;
  bool cruceAnteriorValido = pulse_timerAnteriorCruceValido;
  pulse_timerSignalAnteriorCruce = SignalTimer;
  pulse_timerTiempoAnteriorCruceUs = tiempoUs;
  pulse_timerAnteriorCruceValido = true;

  // GRAFICA GUIA: se dibuja tambien durante los primeros 10 s. Se usa la
  // lectura ADC real capturada por la tarea fija de 200 Hz, como Serial Plotter.
  pulse_agregarGraficaGuiaRaw(raw, tiempoUs);

  // Durante la estabilizacion adicional se conserva la adquisicion fija de
  // 200 Hz para adaptar baseline y nivel AC, pero NO se aceptan latidos/IBI.
  // De este modo los 10 s agregados son realmente previos a las muestras
  // utilizadas para calcular la frecuencia cardiaca.
  if (!pulse_sensorActivo || pulse_enEstabilizacionAdicionalActiva()) {
    pulse_timerP = pulse_timerSignalSuave;
    pulse_timerT = pulse_timerSignalSuave;
    pulse_timerThresh = pulse_timerSignalSuave;
    pulse_timerAmp = 100.0f;
    pulse_timerPulse = false;
    pulse_timerFirstBeat = true;
    pulse_timerSecondBeat = false;
    pulse_timerLastBeatUs = 0;
    pulse_timerIBI = 600UL;
    pulse_timerRateCount = 0;
    pulse_timerLatidosAceptados = 0;
    pulse_timerBPM = 0.0f;
    pulse_timerBPMValido = false;
    pulse_timerDispersionIBI = 999.0f;
    pulse_timerCalidad = 0.0f;
    pulse_timerAnteriorCruceValido = false;
    pulse_timerTiempoAnteriorCruceUs = 0;
    return;
  }


  // Detector PBA independiente: usa la misma muestra fija de 200 Hz, pero
  // identifica el latido por cruce ascendente de la componente AC y valida
  // la amplitud completa del ciclo. Sirve de verificacion cruzada del umbral.
  pulse_pbaProcesarMuestra(pulse_timerAC, tiempoUs);

  uint32_t N = 0;
  if (pulse_timerLastBeatUs > 0) N = (uint32_t)((tiempoUs - pulse_timerLastBeatUs) / 1000UL);
  else N = (uint32_t)((tiempoUs - pulse_timerInicioDetectorUs) / 1000UL);

  unsigned long esperaTresQuintos = (pulse_timerIBI / 5UL) * 3UL;

  // Principio original: buscar el valle solamente despues de haber esperado
  // 3/5 del ultimo IBI para no confundir la onda dicrota con un nuevo pulso.
  if (SignalTimer < pulse_timerThresh && N > esperaTresQuintos) {
    if (SignalTimer < pulse_timerT) pulse_timerT = SignalTimer;
  }

  // Principio original: conservar el maximo por encima del umbral.
  if (SignalTimer > pulse_timerThresh && SignalTimer > pulse_timerP) {
    pulse_timerP = SignalTimer;
  }

  if (N > 250UL) {
    if (SignalTimer > pulse_timerThresh && !pulse_timerPulse && N > esperaTresQuintos) {
      pulse_timerPulse = true;
      uint32_t beatActualUs = tiempoUs;

      // Interpolacion lineal del cruce ascendente. Con muestras separadas 5 ms,
      // el cruce suele ocurrir entre ambas; usar solo tiempoUs introduce saltos
      // de cuantizacion de hasta una muestra completa.
      if (cruceAnteriorValido && SignalTimer > SignalTimerAnterior) {
        float denominadorCruce = SignalTimer - SignalTimerAnterior;
        if (fabsf(denominadorCruce) > 0.0001f) {
          float fraccionCruce = (pulse_timerThresh - SignalTimerAnterior) / denominadorCruce;
          if (fraccionCruce < 0.0f) fraccionCruce = 0.0f;
          if (fraccionCruce > 1.0f) fraccionCruce = 1.0f;
          uint32_t deltaTiempoUs = (uint32_t)(tiempoUs - tiempoTimerAnteriorUs);
          beatActualUs = tiempoTimerAnteriorUs +
            (uint32_t)roundf(fraccionCruce * (float)deltaTiempoUs);
        }
      }
      pulse_timerUltimoCruceInterpoladoUs = beatActualUs;

      // El primer latido solo establece la referencia temporal, igual que en
      // el codigo clasico. No se publica su IBI porque aun no es confiable.
      if (pulse_timerFirstBeat) {
        pulse_timerFirstBeat = false;
        pulse_timerSecondBeat = true;
        pulse_timerLastBeatUs = beatActualUs;
        return;
      }

      unsigned long ibiMedido = (unsigned long)((beatActualUs - pulse_timerLastBeatUs) / 1000UL);
      unsigned long ibiUsado = ibiMedido;

      bool amplitudOK =
        pulse_timerAmp >= PULSE_TIMER_AMPLITUD_MIN &&
        pulse_timerAmp <= PULSE_TIMER_AMPLITUD_MAX &&
        pulse_timerAcLevel >= PULSE_TIMER_AC_MIN;

      if (pulse_timerSecondBeat) {
        if (ibiMedido >= IBI_SENSOR_MIN_MS && ibiMedido <= IBI_SENSOR_MAX_MS && amplitudOK) {
          pulse_timerSecondBeat = false;
          pulse_timerIBI = ibiMedido;
          pulse_timerRateCount = 0;
          for (int i = 0; i < PULSE_TIMER_RATE_N; i++) pulse_timerRateIBI[i] = 0.0f;
          pulse_timerLatidosAceptados = 2;
          pulse_timerLastBeatUs = beatActualUs;
          // Se guarda UN intervalo realmente medido. La version clasica suele
          // sembrar el arreglo con copias del segundo IBI para arrancar rapido;
          // aqui se prioriza exactitud porque disponemos de una ventana larga.
          pulse_timerGuardarIBI(ibiMedido);
        }
      } else if (amplitudOK && pulse_timerCorregirYValidarIBI(ibiMedido, ibiUsado)) {
        pulse_timerIBI = ibiUsado;
        pulse_timerLastBeatUs = beatActualUs;
        if (pulse_timerLatidosAceptados < 65000) pulse_timerLatidosAceptados++;
        pulse_timerGuardarIBI(ibiUsado);
      }
    }
  }

  // Principio original: al caer por debajo del umbral termina el pulso,
  // se calcula amplitud P-T y el nuevo umbral se coloca en el 50 %.
  if (SignalTimer < pulse_timerThresh && pulse_timerPulse) {
    pulse_timerPulse = false;
    float amplitudNueva = pulse_timerP - pulse_timerT;
    if (amplitudNueva >= PULSE_TIMER_AMPLITUD_MIN && amplitudNueva <= PULSE_TIMER_AMPLITUD_MAX) {
      pulse_timerAmp = amplitudNueva;
      pulse_timerThresh = pulse_timerT + pulse_timerAmp * 0.50f;
    } else {
      pulse_timerThresh += 0.08f * (pulse_timerBaseline - pulse_timerThresh);
      pulse_timerAmp = max(PULSE_TIMER_AMPLITUD_MIN, min(PULSE_TIMER_AMPLITUD_MAX, amplitudNueva));
    }
    pulse_timerP = pulse_timerThresh;
    pulse_timerT = pulse_timerThresh;
  }

  // Si se pierde el ritmo durante varios segundos se reinicia solamente el
  // detector de umbral, igual que el bloque N > 2500 del codigo clasico.
  if (pulse_timerLastBeatUs > 0 &&
      (uint32_t)((tiempoUs - pulse_timerLastBeatUs) / 1000UL) > PULSE_TIMER_SIN_LATIDO_RESET_MS) {
    float base = pulse_timerBaseline;
    pulse_timerP = base;
    pulse_timerT = base;
    pulse_timerThresh = base;
    pulse_timerAmp = 100.0f;
    pulse_timerPulse = false;
    pulse_timerFirstBeat = true;
    pulse_timerSecondBeat = false;
    pulse_timerLastBeatUs = 0;
    pulse_timerIBI = 600UL;
    pulse_timerRateCount = 0;
    pulse_timerLatidosAceptados = 0;
    pulse_timerBPM = 0.0f;
    pulse_timerBPMValido = false;
    pulse_timerCalidad = 0.0f;
    pulse_timerDispersionIBI = 999.0f;
    pulse_timerIBIRobustoMs = 0.0f;
    pulse_timerIBIUsadosRobustos = 0;
    pulse_timerAnteriorCruceValido = false;
    pulse_timerTiempoAnteriorCruceUs = 0;
  }
}

void pulse_procesarMuestreoFijoPendiente() {
  if (!PULSE_USAR_MUESTREO_FIJO_500HZ || !pulse_muestreoFijoHabilitado) return;

  PulseMuestraFija500Hz muestra;
  int procesadas = 0;
  // 320 muestras = 640 ms. Normalmente el buffer contiene solo unas pocas;
  // este limite permite recuperar atraso sin bloquear demasiado el servidor.
  while (procesadas < 320 && pulse_timerExtraerMuestra(muestra)) {
    pulse_timerProcesarMuestra(muestra.adc, muestra.tiempoUs);
    procesadas++;
  }
}

float pulse_calcularBPMMuestreoFijo(bool &ok, float &dispersion, float &calidad) {
  pulse_timerActualizarCalidad();
  ok = pulse_timerBPMValido;
  dispersion = pulse_timerDispersionIBI;
  calidad = pulse_timerCalidad;
  if (!ok) return 0.0f;
  if (pulse_timerBPM < BPM_SENSOR_MIN || pulse_timerBPM > BPM_SENSOR_MAX) {
    ok = false;
    return 0.0f;
  }
  return pulse_timerBPM;
}

void pulse_integrarBPMMuestreoFijo() {
  if (!PULSE_USAR_MUESTREO_FIJO_500HZ) return;
  if (!pulse_sensorActivo || pulse_estabilizando || pulse_lecturaCongelada) return;

  bool timerOK = false;
  float dispersion = 999.0f;
  float calidad = 0.0f;
  float bpmTimer = pulse_calcularBPMMuestreoFijo(timerOK, dispersion, calidad);

  bool pbaOK = false;
  float pbaCalidad = 0.0f;
  float pbaCV = 999.0f;
  float bpmPBA = pulse_pbaCalcularBPM(pbaOK, pbaCalidad, pbaCV);

  // Primero se forma un candidato independiente de la ruta original de 100 Hz.
  // Si umbral y PBA coinciden, se promedian por calidad. Si discrepan, solo se
  // usa el que muestre una ventaja clara; así no se fuerza un número dudoso.
  float bpmOptico = 0.0f;
  float calidadOptica = 0.0f;
  if (timerOK && pbaOK) {
    float diferenciaTP = fabsf(bpmTimer - bpmPBA);
    if (diferenciaTP <= max(7.0f, 0.075f * (0.5f * (bpmTimer + bpmPBA)))) {
      float wt = 0.70f + 0.60f * calidad;
      float wp = 0.75f + 0.65f * pbaCalidad;
      bpmOptico = (wt * bpmTimer + wp * bpmPBA) / (wt + wp);
      calidadOptica = max(calidad, pbaCalidad);
    } else if (pbaCalidad >= calidad + 0.18f) {
      bpmOptico = bpmPBA;
      calidadOptica = pbaCalidad;
    } else if (calidad >= pbaCalidad + 0.18f) {
      bpmOptico = bpmTimer;
      calidadOptica = calidad;
    } else {
      return;
    }
  } else if (timerOK) {
    bpmOptico = bpmTimer;
    calidadOptica = calidad;
  } else if (pbaOK) {
    bpmOptico = bpmPBA;
    calidadOptica = pbaCalidad;
  } else {
    return;
  }

  if (!pulse_bpmValido || pulse_bpm < BPM_SENSOR_MIN || pulse_bpm > BPM_SENSOR_MAX) {
    pulse_bpm = bpmOptico;
    pulse_bpmValido = true;
    return;
  }

  float bpmOriginal = pulse_bpm;
  float diferencia = fabsf(bpmOptico - bpmOriginal);
  float fusion = bpmOriginal;

  if (diferencia <= 10.0f) {
    // El candidato de tiempo fijo/PBA recibe mas peso porque no depende del
    // ritmo del servidor web ni de la carga del loop principal.
    fusion = 0.74f * bpmOptico + 0.26f * bpmOriginal;
  } else {
    float relacionOriginalOptico = (bpmOptico > 0.0f) ? bpmOriginal / bpmOptico : 1.0f;
    float relacionOpticoOriginal = (bpmOriginal > 0.0f) ? bpmOptico / bpmOriginal : 1.0f;

    if (relacionOriginalOptico >= 1.72f && relacionOriginalOptico <= 2.28f && calidadOptica >= 0.64f) {
      fusion = bpmOptico;
    } else if (relacionOpticoOriginal >= 1.72f && relacionOpticoOriginal <= 2.28f) {
      fusion = bpmOriginal;
    } else if (calidadOptica >= 0.80f &&
               (pulse_stableIBICount < 3 || pulse_bpmCount < 3)) {
      fusion = bpmOptico;
    } else {
      return;
    }
  }

  if (fusion >= BPM_SENSOR_MIN && fusion <= BPM_SENSOR_MAX) {
    pulse_bpm = fusion;
    pulse_bpmValido = true;
  }
}

int pulse_leerADCMejorado() {
  // Cuando el muestreo fijo esta activo, el ADC ya fue leido por la tarea de
  // 200 Hz. Se reutiliza la ultima muestra temporalmente filtrada y se evita
  // hacer una segunda conversion ADC simultanea desde el loop principal.
  if (PULSE_USAR_MUESTREO_FIJO_500HZ && pulse_muestreoFijoHabilitado) {
    return pulse_timerUltimoRawFiltrado;
  }
  const int N = 9;
  int v[N];
  for (int i = 0; i < N; i++) {
    v[i] = analogRead(PULSE_PIN);
    delayMicroseconds(70);
  }
  for (int i = 0; i < N - 1; i++) {
    for (int j = i + 1; j < N; j++) {
      if (v[j] < v[i]) { int aux = v[i]; v[i] = v[j]; v[j] = aux; }
    }
  }
  long suma = 0;
  for (int i = 2; i <= 6; i++) suma += v[i];
  return suma / 5;
}

float pulse_softLimit(float x, float limit) {
  return limit * tanh(x / limit);
}

void pulse_ordenarArray(float datos[], int n) {
  for (int i = 0; i < n - 1; i++) {
    for (int j = i + 1; j < n; j++) {
      if (datos[j] < datos[i]) { float aux = datos[i]; datos[i] = datos[j]; datos[j] = aux; }
    }
  }
}

float pulse_desviacionArray(float datos[], int n, float media) {
  if (n <= 1) return 999;
  float suma = 0;
  for (int i = 0; i < n; i++) {
    float d = datos[i] - media;
    suma += d * d;
  }
  return sqrt(suma / n);
}

float pulse_promedioBPMRobusto() {
  if (pulse_bpmCount <= 0) return 0;

  float temp[PULSE_BPM_AVG_N];
  for (int i = 0; i < pulse_bpmCount; i++) temp[i] = pulse_bpmBuffer[i];
  pulse_ordenarArray(temp, pulse_bpmCount);

  int inicio = 0;
  int fin = pulse_bpmCount;
  if (pulse_bpmCount >= 5) { inicio = 1; fin = pulse_bpmCount - 1; }

  float suma = 0;
  int n = 0;
  for (int i = inicio; i < fin; i++) { suma += temp[i]; n++; }
  if (n <= 0) return temp[pulse_bpmCount / 2];
  return suma / n;
}

void pulse_limpiarLecturaConfiable() {
  pulse_lecturaCongelada = false;
  pulse_lecturaConfiable = false;
  pulse_bpmCongelado = 0;
  pulse_rawCongelado = 0;
  pulse_acCongelado = 0;
  pulse_bpmReliableCount = 0;
  pulse_lastReliableStore = 0;
  for (int i = 0; i < PULSE_BPM_RELIABLE_N; i++) pulse_bpmReliableBuffer[i] = 0;
  pulse_resetSeleccionMayorFiabilidad();
}

float pulse_calcularBPMConfiable(bool &ok) {
  ok = false;

  // La regla de 10 picos NO bloquea los BPM normales. Solo se aplica al
  // resultado si el candidato final supera 120 BPM.

  // REVISION BPM 2026-09-10:
  // El lobulo se resuelve PRIMERO con estimadores del propio lobulo. Ya no se
  // fuerza hacia el MAX30102, porque una lectura 2x del MAX podia arrastrar a
  // toda la cadena y terminar publicada como 150-180 BPM.
  float candidatos[4];
  float pesos[4];
  int n = 0;

  bool consensoOK = false;
  float calidadConsenso = 0.0f;
  float bpmConsenso = pulse_calcularBPMConsensoOximetro(consensoOK, calidadConsenso);
  if (consensoOK && bpmConsenso >= BPM_SENSOR_MIN && bpmConsenso <= BPM_SENSOR_MAX) {
    candidatos[n] = bpmConsenso;
    pesos[n] = 1.00f + 0.55f * calidadConsenso;
    n++;
  }

  bool autoOK = false;
  float bpmAuto = pulse_calcularBPMAutocorrelacion(autoOK);
  if (autoOK && bpmAuto >= BPM_SENSOR_MIN && bpmAuto <= BPM_SENSOR_MAX &&
      pulse_autocorrCalidad >= 0.32f) {
    candidatos[n] = bpmAuto;
    pesos[n] = 0.95f + 0.55f * pulse_autocorrCalidad;
    n++;
  }

  bool ibiOK = false;
  float dispersionIBI = 999.0f;
  float bpmIBI = pulse_calcularBPMDesdeIBIRobusto(ibiOK, dispersionIBI);
  if (ibiOK && bpmIBI >= BPM_SENSOR_MIN && bpmIBI <= BPM_SENSOR_MAX) {
    float ibiRef = 60000.0f / bpmIBI;
    float cv = (ibiRef > 0.0f) ? dispersionIBI / ibiRef : 1.0f;
    float q = max(0.0f, min(1.0f, 1.0f - cv / 0.14f));
    candidatos[n] = bpmIBI;
    pesos[n] = 0.90f + 0.45f * q;
    n++;
  }

  if (pulse_bpmMejoradoValido &&
      pulse_bpmMejorado >= BPM_SENSOR_MIN &&
      pulse_bpmMejorado <= BPM_SENSOR_MAX) {
    candidatos[n] = pulse_bpmMejorado;
    pesos[n] = 0.80f;
    n++;
  }

  if (n <= 0) return 0.0f;

  // Se busca el grupo de estimadores que concuerda mejor. Esto es mas robusto
  // que seleccionar un solo detector y evita que un pico dicroto domine.
  float mejorCentro = 0.0f;
  float mejorPeso = -1.0f;
  int mejorUsados = 0;

  for (int i = 0; i < n; i++) {
    float centro = candidatos[i];
    float tolerancia = max(7.0f, centro * 0.085f);
    float sumaP = 0.0f;
    int usados = 0;

    for (int j = 0; j < n; j++) {
      if (fabsf(candidatos[j] - centro) <= tolerancia) {
        sumaP += pesos[j];
        usados++;
      }
    }

    if (usados > mejorUsados ||
        (usados == mejorUsados && sumaP > mejorPeso)) {
      mejorUsados = usados;
      mejorPeso = sumaP;
      mejorCentro = centro;
    }
  }

  // Un unico estimador solo se acepta si existe evidencia temporal suficiente.
  if (mejorUsados < 2) {
    bool evidenciaFuerte =
      pulse_ibiRobustCount >= 7 &&
      pulse_bpmCount >= 4 &&
      pulse_stableIBICount >= 3;

    if (!evidenciaFuerte || mejorPeso < 1.15f) return 0.0f;
  }

  float tolerancia = max(7.0f, mejorCentro * 0.085f);
  double suma = 0.0;
  double sumaPesos = 0.0;
  for (int i = 0; i < n; i++) {
    if (fabsf(candidatos[i] - mejorCentro) <= tolerancia) {
      suma += (double)candidatos[i] * (double)pesos[i];
      sumaPesos += (double)pesos[i];
    }
  }

  if (sumaPesos <= 0.0) return 0.0f;
  float salida = (float)(suma / sumaPesos);
  if (salida < BPM_SENSOR_MIN || salida > BPM_SENSOR_MAX) return 0.0f;

  // Solo los valores >120 necesitan la confirmacion de 10 picos altos seguidos.
  if (!pulse_bpmAltoConfirmado(salida)) return 0.0f;

  ok = true;
  return salida;
}


// =====================================================
//  SELECCION DE LA LECTURA BPM DE MAYOR FIABILIDAD
// =====================================================
// Este bloque es estrictamente aditivo. No reemplaza filtros, detectores,
// buffers ni estimadores existentes. Cada vez que el codigo original acepta
// una lectura BPM fiable, se calcula un indice de 0 a 100 y se conserva la
// mejor lectura observada durante los 20 s (+ extension, si corresponde).
void pulse_resetSeleccionMayorFiabilidad() {
  mayorFiabilidadBPMPulso = -1.0f;
  mejorLecturaBPMPulsoDisponible = false;
  totalLecturasBPMPulsoEvaluadas = 0;
  pulse_fiabilidadBPMSeleccionada = 0.0f;
  mejorLecturaBPMPulso.bpm = 0.0f;
  mejorLecturaBPMPulso.fiabilidad = 0.0f;
  mejorLecturaBPMPulso.ac = 0.0f;
  mejorLecturaBPMPulso.dispersion = 999.0f;
  mejorLecturaBPMPulso.muestras = 0;
  mejorLecturaBPMPulso.tiempoMs = 0;
}

float pulse_calcularFiabilidadInstantanea(float bpmCandidato) {
  if (!pulse_sensorActivo || !isfinite(bpmCandidato) ||
      bpmCandidato < BPM_SENSOR_MIN || bpmCandidato > BPM_SENSOR_MAX) {
    return 0.0f;
  }

  float fiabilidad = 15.0f;

  // 1) Cantidad de evidencia disponible: maximo 25 puntos.
  float aporteMuestras =
    (float)pulse_bpmReliableCount * 0.85f +
    (float)pulse_ibiRobustCount * 1.00f +
    (float)pulse_stableIBICount * 0.65f +
    (float)pulse_bpmCount * 0.50f;
  if (aporteMuestras > 25.0f) aporteMuestras = 25.0f;
  fiabilidad += aporteMuestras;

  // 2) Calidad de la senal analogica: maximo 20 puntos.
  if (pulse_acLevel >= PULSE_HUMAN_AC_MIN && pulse_acLevel < PULSE_MAX_MOTION_AC) {
    fiabilidad += 15.0f;
  } else if (pulse_acLevel >= PULSE_SENSOR_AC_MIN && pulse_acLevel < PULSE_MAX_MOTION_AC) {
    fiabilidad += 7.0f;
  }
  if (pulse_dedoHumanoConfirmado) fiabilidad += 5.0f;

  // 3) Estabilidad de las lecturas acumuladas: maximo 20 puntos.
  float dispersion = 999.0f;
  if (pulse_bpmReliableCount >= 2) {
    dispersion = pulse_desviacionArray(
      pulse_bpmReliableBuffer,
      pulse_bpmReliableCount,
      bpmCandidato
    );
    if (dispersion <= 3.0f) fiabilidad += 20.0f;
    else if (dispersion <= 5.5f) fiabilidad += 16.0f;
    else if (dispersion <= 8.0f) fiabilidad += 12.0f;
    else if (dispersion <= 12.0f) fiabilidad += 8.0f;
    else if (dispersion <= 17.0f) fiabilidad += 4.0f;
  } else if (pulse_bpmCount >= 2) {
    dispersion = pulse_desviacionArray(pulse_bpmBuffer, pulse_bpmCount, bpmCandidato);
    if (dispersion <= 6.0f) fiabilidad += 10.0f;
    else if (dispersion <= 12.0f) fiabilidad += 5.0f;
  }

  // 4) Concordancia con estimadores independientes del mismo lobulo:
  //    detector mejorado, IBI robusto y detector temporizado a 200 Hz.
  //    Maximo 15 puntos.
  float sumaDiferencias = 0.0f;
  int estimadoresValidos = 0;

  if (pulse_bpmMejoradoValido &&
      pulse_bpmMejorado >= BPM_SENSOR_MIN && pulse_bpmMejorado <= BPM_SENSOR_MAX) {
    sumaDiferencias += fabsf(pulse_bpmMejorado - bpmCandidato);
    estimadoresValidos++;
  }

  bool ibiOK = false;
  float dispersionIBI = 999.0f;
  float bpmIBI = pulse_calcularBPMDesdeIBIRobusto(ibiOK, dispersionIBI);
  if (ibiOK && bpmIBI >= BPM_SENSOR_MIN && bpmIBI <= BPM_SENSOR_MAX) {
    sumaDiferencias += fabsf(bpmIBI - bpmCandidato);
    estimadoresValidos++;
  }

  bool timerOK = false;
  float timerDispersion = 999.0f;
  float timerCalidad = 0.0f;
  float timerBPM = pulse_calcularBPMMuestreoFijo(timerOK, timerDispersion, timerCalidad);
  if (timerOK && timerBPM >= BPM_SENSOR_MIN && timerBPM <= BPM_SENSOR_MAX) {
    sumaDiferencias += fabsf(timerBPM - bpmCandidato);
    estimadoresValidos++;
  }

  if (estimadoresValidos >= 2) {
    float diferenciaMedia = sumaDiferencias / (float)estimadoresValidos;
    if (diferenciaMedia <= 3.0f) fiabilidad += 15.0f;
    else if (diferenciaMedia <= 6.0f) fiabilidad += 12.0f;
    else if (diferenciaMedia <= 10.0f) fiabilidad += 8.0f;
    else if (diferenciaMedia <= 16.0f) fiabilidad += 4.0f;
  } else if (estimadoresValidos == 1) {
    if (sumaDiferencias <= 6.0f) fiabilidad += 6.0f;
    else if (sumaDiferencias <= 12.0f) fiabilidad += 3.0f;
  }

  // 5) Tiempo de contacto util: maximo 5 puntos.
  unsigned long duracion = 0;
  if (pulse_sensorDetectedTime > 0 && millis() >= pulse_sensorDetectedTime) {
    duracion = millis() - pulse_sensorDetectedTime;
  }
  if (duracion >= 18000UL) fiabilidad += 5.0f;
  else if (duracion >= 12000UL) fiabilidad += 3.0f;

  if (!isfinite(fiabilidad) || fiabilidad < 0.0f) fiabilidad = 0.0f;
  if (fiabilidad > 100.0f) fiabilidad = 100.0f;
  return fiabilidad;
}

void pulse_evaluarMejorLecturaPorFiabilidad() {
  if (pulse_lecturaCongelada || pulse_enEstabilizacionAdicionalActiva()) return;
  if (!pulse_sensorActivo || pulse_bpmReliableCount <= 0) return;

  bool candidatoOK = false;
  float candidato = pulse_calcularBPMConfiable(candidatoOK);
  if (!candidatoOK || candidato < BPM_SENSOR_MIN || candidato > BPM_SENSOR_MAX) return;

  float fiabilidad = pulse_calcularFiabilidadInstantanea(candidato);
  if (fiabilidad <= 0.0f) return;

  totalLecturasBPMPulsoEvaluadas++;

  if (!mejorLecturaBPMPulsoDisponible || fiabilidad > mayorFiabilidadBPMPulso) {
    float dispersion = 999.0f;
    if (pulse_bpmReliableCount >= 2) {
      dispersion = pulse_desviacionArray(
        pulse_bpmReliableBuffer,
        pulse_bpmReliableCount,
        candidato
      );
    }

    mayorFiabilidadBPMPulso = fiabilidad;
    mejorLecturaBPMPulsoDisponible = true;
    mejorLecturaBPMPulso.bpm = candidato;
    mejorLecturaBPMPulso.fiabilidad = fiabilidad;
    mejorLecturaBPMPulso.ac = pulse_acLevel;
    mejorLecturaBPMPulso.dispersion = dispersion;
    mejorLecturaBPMPulso.muestras = pulse_bpmReliableCount;
    mejorLecturaBPMPulso.tiempoMs = millis();

    Serial.print("Nueva mejor lectura BPM del lobulo: ");
    Serial.print(mejorLecturaBPMPulso.bpm, 1);
    Serial.print(" BPM | Fiabilidad: ");
    Serial.print(mejorLecturaBPMPulso.fiabilidad, 1);
    Serial.println(" %");
  }
}

void pulse_registrarBPMFiable() {
  if (pulse_lecturaCongelada) return;
  if (pulse_enEstabilizacionAdicionalActiva()) return;

  if (!pulse_sensorActivo) return;
  if (!pulse_bpmValido) return;
  if (pulse_bpm < BPM_SENSOR_MIN || pulse_bpm > BPM_SENSOR_MAX) return;

  unsigned long now = millis();
  if (now - pulse_lastReliableStore < 500) return;
  pulse_lastReliableStore = now;

  if (pulse_bpmReliableCount > 0) {
    float ultimo = pulse_bpmReliableBuffer[pulse_bpmReliableCount - 1];
    if (fabs(pulse_bpm - ultimo) > 28.0) return;
  }

  if (pulse_bpmReliableCount < PULSE_BPM_RELIABLE_N) {
    pulse_bpmReliableBuffer[pulse_bpmReliableCount++] = pulse_bpm;
  } else {
    for (int i = 0; i < PULSE_BPM_RELIABLE_N - 1; i++) pulse_bpmReliableBuffer[i] = pulse_bpmReliableBuffer[i + 1];
    pulse_bpmReliableBuffer[PULSE_BPM_RELIABLE_N - 1] = pulse_bpm;
  }

  // Evaluacion aditiva: no cambia la lectura actual, solo recuerda la de mayor fiabilidad.
  pulse_evaluarMejorLecturaPorFiabilidad();
}

// =====================================================
//  ARRANQUE RAPIDO Y VALIDACION DE DOBLE PICO EN EL LOBULO
// =====================================================
void pulse_rebaselineRapidoAlDetectarLobulo() {
  // El contacto con el lobulo genera un escalon DC grande. Se toma el valor
  // actual como nueva linea base, sin esperar varios segundos a que decaiga.
  pulse_rawSmooth = (float)pulse_rawPulse;
  pulse_baselineADC = (float)pulse_rawPulse;
  pulse_acSignal = 0.0f;
  pulse_fastSignal = 0.0f;
  pulse_slowSignal = 0.0f;
  pulse_bandSignal = 0.0f;
  pulse_ppgFiltered = 0.0f;
  pulse_bpmFiltered = 0.0f;
  pulse_visualPulse = 0.0f;
  pulse_visualBaseline = 0.0f;
  pulse_visualSuavizado2 = 0.0f;
  pulse_plotPulse = 2048.0f;
  pulse_plotAnteriorRobusto = 2048.0f;
  pulse_peakVisual = 18.0f;
  pulse_gananciaPlot = 7.0f;
  pulse_resetFiltroDeteccionRobusto();
  pulse_resetFiltroSenalMejorada();
  pulse_resetAutocorrelacion();
  pulse_resetPromedioGrafica();
  // pulseGraph NO se limpia aqui. Solo se limpia al comenzar una nueva
  // subetapa del lobulo, para que una re-deteccion no destruya la curva.
  // La grafica guia se reinicia al detectar un nuevo contacto para que su
  // eje X comience en 0 s y muestre completos los 10 s iniciales.
  pulse_limpiarGraficaGuiaRaw();
  pulse_resetMuestreoFijo500Hz((float)pulse_rawPulse);

  // Estas banderas evitan que la grafica vuelva a borrarse a los 2.2 s o
  // cuando aparece el primer BPM. La curva queda continua desde el inicio.
  pulse_graficaLimpiaTrasEstabilizacion = true;
  pulse_graficaLimpiaTrasPrimerBPM = true;
}

bool pulse_confirmarIBICortoPersistente(unsigned long ibiActualMs) {
  if (pulse_lastGoodIBI == 0 || ibiActualMs == 0) return false;

  float razon = (float)ibiActualMs / (float)pulse_lastGoodIBI;
  if (razon >= 0.68f) {
    pulse_ibiCortoPendienteMs = 0;
    pulse_ibiCortoPersistencia = 0;
    return true;
  }

  if (pulse_ibiCortoPendienteMs == 0 ||
      fabsf((float)ibiActualMs - (float)pulse_ibiCortoPendienteMs) <=
      max(35.0f, (float)pulse_ibiCortoPendienteMs * 0.16f)) {
    pulse_ibiCortoPendienteMs = ibiActualMs;
    if (pulse_ibiCortoPersistencia < 6) pulse_ibiCortoPersistencia++;
  } else {
    pulse_ibiCortoPendienteMs = ibiActualMs;
    pulse_ibiCortoPersistencia = 1;
  }

  // Tres intervalos cortos parecidos confirman un cambio sostenido.
  return pulse_ibiCortoPersistencia >= 3;
}

// =====================================================
//  CONFIRMACION DE CAMBIO REAL: VARIOS PICOS CONSECUTIVOS
// =====================================================
// Los picos morfologicamente validos se observan aun cuando el filtro
// principal rechaza temporalmente el salto. Un nuevo ritmo se acepta solo
// cuando los intervalos entre esos picos producen BPM parecidos de forma
// consecutiva. La alternancia corto-largo tipica de un doble pico no logra
// acumular persistencia y por tanto permanece rechazada.
#define PULSE_CAMBIO_RITMO_REPETICIONES 3
#define PULSE_CAMBIO_RITMO_REPETICIONES_MULTIPLO 5
float pulse_bpmCambioCandidato = 0.0f;
uint8_t pulse_bpmCambioPersistencia = 0;
unsigned long pulse_ultimoPicoEvaluadoCambioUs = 0;
unsigned long pulse_ultimoCambioRitmoConfirmadoMs = 0;
bool pulse_cambioRitmoConfirmado = false;
float pulse_bpmCambioConfirmado = 0.0f;

float pulse_bpmSalidaEstable = 0.0f;
bool pulse_bpmSalidaEstableValida = false;

void pulse_resetCambioRitmoPersistente() {
  pulse_bpmCambioCandidato = 0.0f;
  pulse_bpmCambioPersistencia = 0;
  pulse_ultimoPicoEvaluadoCambioUs = 0;
  pulse_ultimoCambioRitmoConfirmadoMs = 0;
  pulse_cambioRitmoConfirmado = false;
  pulse_bpmCambioConfirmado = 0.0f;
}

void pulse_resetSalidaBPMEstable() {
  pulse_bpmSalidaEstable = 0.0f;
  pulse_bpmSalidaEstableValida = false;
}

bool pulse_cambioRitmoConfirmadoReciente() {
  return pulse_cambioRitmoConfirmado &&
         (millis() - pulse_ultimoCambioRitmoConfirmadoMs <= 5500UL);
}

bool pulse_confirmarCambioRitmoPorRepeticion(
  unsigned long picoActualUs, float bpmBase, float &bpmConfirmado
) {
  bpmConfirmado = 0.0f;
  if (picoActualUs == 0) return false;

  if (pulse_ultimoPicoEvaluadoCambioUs == 0) {
    pulse_ultimoPicoEvaluadoCambioUs = picoActualUs;
    return false;
  }

  unsigned long ibiEntreCandidatosUs =
    (unsigned long)(picoActualUs - pulse_ultimoPicoEvaluadoCambioUs);
  pulse_ultimoPicoEvaluadoCambioUs = picoActualUs;

  const unsigned long ibiMinUs = IBI_SENSOR_MIN_MS * 1000UL;
  const unsigned long ibiMaxUs = IBI_SENSOR_MAX_MS * 1000UL;
  if (ibiEntreCandidatosUs < ibiMinUs || ibiEntreCandidatosUs > ibiMaxUs) {
    pulse_bpmCambioPersistencia = 0;
    pulse_bpmCambioCandidato = 0.0f;
    return false;
  }

  float bpmEntreCandidatos = 60000000.0f / (float)ibiEntreCandidatosUs;
  if (bpmEntreCandidatos < BPM_SENSOR_MIN || bpmEntreCandidatos > BPM_SENSOR_MAX) return false;
  if (bpmBase < BPM_SENSOR_MIN || bpmBase > BPM_SENSOR_MAX) return false;

  float limiteNormal = max(16.0f, bpmBase * 0.18f);
  if (fabsf(bpmEntreCandidatos - bpmBase) <= limiteNormal) {
    pulse_bpmCambioPersistencia = 0;
    pulse_bpmCambioCandidato = 0.0f;
    pulse_cambioRitmoConfirmado = false;
    return false;
  }

  float toleranciaRepeticion = max(5.0f, pulse_bpmCambioCandidato * 0.075f);
  if (pulse_bpmCambioPersistencia > 0 &&
      fabsf(bpmEntreCandidatos - pulse_bpmCambioCandidato) <= toleranciaRepeticion) {
    pulse_bpmCambioCandidato =
      0.65f * pulse_bpmCambioCandidato + 0.35f * bpmEntreCandidatos;
    if (pulse_bpmCambioPersistencia < 10) pulse_bpmCambioPersistencia++;
  } else {
    pulse_bpmCambioCandidato = bpmEntreCandidatos;
    pulse_bpmCambioPersistencia = 1;
  }

  float relacion = pulse_bpmCambioCandidato / bpmBase;
  bool cercanoADobleOMitad =
    (relacion >= 1.72f && relacion <= 2.28f) ||
    (relacion >= 0.43f && relacion <= 0.60f);
  uint8_t repeticionesNecesarias = cercanoADobleOMitad ?
    PULSE_CAMBIO_RITMO_REPETICIONES_MULTIPLO :
    PULSE_CAMBIO_RITMO_REPETICIONES;

  if (pulse_bpmCambioPersistencia < repeticionesNecesarias) return false;

  pulse_cambioRitmoConfirmado = true;
  pulse_bpmCambioConfirmado = pulse_bpmCambioCandidato;
  pulse_ultimoCambioRitmoConfirmadoMs = millis();
  bpmConfirmado = pulse_bpmCambioConfirmado;
  return true;
}

float pulse_aplicarSuavizadoSalidaBPM(float entrada) {
  if (!isfinite(entrada) || entrada < BPM_SENSOR_MIN || entrada > BPM_SENSOR_MAX) {
    return pulse_bpmSalidaEstableValida ? pulse_bpmSalidaEstable : entrada;
  }

  if (!pulse_bpmSalidaEstableValida) {
    pulse_bpmSalidaEstable = entrada;
    pulse_bpmSalidaEstableValida = true;
    return pulse_bpmSalidaEstable;
  }

  bool cambioConfirmado = pulse_cambioRitmoConfirmadoReciente();
  float delta = entrada - pulse_bpmSalidaEstable;
  float pasoMaximo = cambioConfirmado ?
    max(8.0f, pulse_bpmSalidaEstable * 0.10f) :
    max(2.5f, pulse_bpmSalidaEstable * 0.035f);

  if (delta > pasoMaximo) delta = pasoMaximo;
  if (delta < -pasoMaximo) delta = -pasoMaximo;

  float alpha = cambioConfirmado ? 0.62f : 0.36f;
  pulse_bpmSalidaEstable += alpha * delta;
  return pulse_bpmSalidaEstable;
}

bool pulse_detectarDoblePicoAlternante(float &bpmCorregido, float &calidad) {
  bpmCorregido = 0.0f;
  calidad = 0.0f;
  if (pulse_ibiRobustCount < 6) return false;

  int inicioCircular = (pulse_ibiRobustCount < PULSE_IBI_ROBUST_N) ?
                       0 : pulse_ibiRobustIndex;
  float secuencia[PULSE_IBI_ROBUST_N];
  for (int i = 0; i < pulse_ibiRobustCount; i++) {
    secuencia[i] = pulse_ibiRobustBuffer[(inicioCircular + i) % PULSE_IBI_ROBUST_N];
  }

  float sumaIBI = 0.0f;
  float sumaDiferencias = 0.0f;
  for (int i = 0; i < pulse_ibiRobustCount; i++) sumaIBI += secuencia[i];
  float mediaIBI = sumaIBI / (float)pulse_ibiRobustCount;
  if (mediaIBI <= 0.0f) return false;

  for (int i = 1; i < pulse_ibiRobustCount; i++) {
    sumaDiferencias += fabsf(secuencia[i] - secuencia[i - 1]);
  }
  float alternancia = (sumaDiferencias / (float)(pulse_ibiRobustCount - 1)) / mediaIBI;
  if (alternancia < 0.13f) return false;

  float sumasPares[PULSE_IBI_ROBUST_N / 2];
  int cantidadPares = 0;
  for (int i = 0; i + 1 < pulse_ibiRobustCount; i += 2) {
    sumasPares[cantidadPares++] = secuencia[i] + secuencia[i + 1];
  }
  if (cantidadPares < 3) return false;

  float sumaPares = 0.0f;
  for (int i = 0; i < cantidadPares; i++) sumaPares += sumasPares[i];
  float mediaPares = sumaPares / (float)cantidadPares;
  float cuadradosPares = 0.0f;
  for (int i = 0; i < cantidadPares; i++) {
    float d = sumasPares[i] - mediaPares;
    cuadradosPares += d * d;
  }
  float cvPares = sqrtf(cuadradosPares / (float)cantidadPares) / mediaPares;
  float relacion = mediaPares / mediaIBI;

  if (cvPares > 0.14f || relacion < 1.70f || relacion > 2.30f) return false;

  float bpmPares = 60000.0f / mediaPares;
  if (bpmPares < BPM_SENSOR_MIN || bpmPares > BPM_SENSOR_MAX) return false;

  calidad = max(0.0f, min(1.0f, (alternancia - 0.10f) * 2.5f + (0.14f - cvPares) * 3.0f));
  if (calidad < 0.35f) return false;

  bpmCorregido = bpmPares;
  return true;
}

float pulse_obtenerBPMRespaldoForzado() {
  bool ok = false;
  float correlacion = 0.0f;
  float v = pulse_calcularBPMAutocorrelacionRelajada(ok, correlacion);
  if (ok) return v;
  bool timerOK = false;
  float timerDispersion = 999.0f;
  float timerCalidad = 0.0f;
  float timerBPM = pulse_calcularBPMMuestreoFijo(timerOK, timerDispersion, timerCalidad);
  if (timerOK && timerCalidad >= 0.55f) return timerBPM;
  if (pulse_bpmMejoradoValido && pulse_bpmMejorado >= BPM_SENSOR_MIN && pulse_bpmMejorado <= BPM_SENSOR_MAX)
    return pulse_bpmMejorado;
  if (pulse_bpmSalidaEstableValida && pulse_bpmSalidaEstable >= BPM_SENSOR_MIN && pulse_bpmSalidaEstable <= BPM_SENSOR_MAX)
    return pulse_bpmSalidaEstable;
  if (pulse_lastGoodIBI >= IBI_SENSOR_MIN_MS && pulse_lastGoodIBI <= IBI_SENSOR_MAX_MS)
    return 60000.0f / (float)pulse_lastGoodIBI;
  if (pulse_bpmCount > 0) {
    float promedio = pulse_promedioBPMRobusto();
    if (promedio >= BPM_SENSOR_MIN && promedio <= BPM_SENSOR_MAX) return promedio;
  }

  // Ultimo nivel de respaldo solicitado: despues de consumir los +10 s de
  // extension se permite publicar la mediana de los IBI reales aceptados por
  // el detector fijo, aunque no haya reunido los 4 latidos exigidos para la
  // bandera de alta confianza. No se usa ningun BPM predeterminado.
  if (pulse_timerRateCount > 0) {
    float ibiRespaldo = pulse_timerMedianaIBI();
    if (ibiRespaldo >= (float)IBI_SENSOR_MIN_MS && ibiRespaldo <= (float)IBI_SENSOR_MAX_MS) {
      float bpmRespaldoIBI = 60000.0f / ibiRespaldo;
      if (bpmRespaldoIBI >= BPM_SENSOR_MIN && bpmRespaldoIBI <= BPM_SENSOR_MAX)
        return bpmRespaldoIBI;
    }
  }
  return 0.0f;
}

bool pulse_medicionSuficientementeEstable() {
  bool ok = false;
  float candidato = pulse_calcularBPMConfiable(ok);
  if (!ok || candidato < BPM_SENSOR_MIN || candidato > BPM_SENSOR_MAX) return false;

  bool ibiOK = false;
  float dispersionIBI = 999.0f;
  float bpmIBI = pulse_calcularBPMDesdeIBIRobusto(ibiOK, dispersionIBI);
  float ibiRefMs = (ibiOK && bpmIBI > 0.0f) ? (60000.0f / bpmIBI) : 0.0f;
  float cvIBI = (ibiRefMs > 0.0f) ? (dispersionIBI / ibiRefMs) : 999.0f;

  bool evidenciaOK =
    pulse_bpmAltoConfirmado(candidato) &&
    pulse_autocorrCount >= 600 &&
    pulse_ibiRobustCount >= 6 &&
    pulse_bpmCount >= 5 &&
    pulse_stableIBICount >= 3 &&
    ibiOK && cvIBI <= 0.14f;

  bool senalOK =
    pulse_sensorActivo &&
    pulse_acLevel >= PULSE_HUMAN_AC_MIN &&
    pulse_acLevel < PULSE_MAX_MOTION_AC;

  float fiabilidad = pulse_calcularFiabilidadInstantanea(candidato);
  return evidenciaOK && senalOK && fiabilidad >= BPM_FIABILIDAD_MIN_SENSOR;
}

void pulse_congelarLectura() {
  if (pulse_lecturaCongelada) return;

  bool ok = false;
  float bpmFinalPulso = pulse_calcularBPMConfiable(ok);

  float bpmDobleCorregido = 0.0f;
  float calidadDoble = 0.0f;
  bool doblePico = pulse_detectarDoblePicoAlternante(
    bpmDobleCorregido, calidadDoble
  );

  bool armonicoCorregido = false;
  if (doblePico && calidadDoble >= 0.40f &&
      bpmDobleCorregido >= BPM_SENSOR_MIN &&
      bpmDobleCorregido <= BPM_SENSOR_MAX) {
    if (!ok) {
      bpmFinalPulso = bpmDobleCorregido;
      ok = true;
      armonicoCorregido = true;
    } else {
      float relacion = bpmFinalPulso / bpmDobleCorregido;
      if ((relacion >= 1.70f && relacion <= 2.30f) ||
          (relacion >= 2.65f && relacion <= 3.35f)) {
        bpmFinalPulso = bpmDobleCorregido;
        armonicoCorregido = true;
      } else if (fabsf(bpmFinalPulso - bpmDobleCorregido) <= 8.0f) {
        bpmFinalPulso = 0.65f * bpmFinalPulso + 0.35f * bpmDobleCorregido;
      }
    }
  }

  // Validacion FINAL antes de declarar confiable la lectura. Se exige que el
  // candidato sea respaldado por al menos dos estimadores del propio lobulo.
  float fiabilidadPrevia = 0.0f;
  int apoyosIndependientes = 0;
  float toleranciaApoyo = max(8.0f, bpmFinalPulso * 0.10f);

  bool ibiFinalOK = false;
  float dispersionIBIFinal = 999.0f;
  float bpmIBIFinal = pulse_calcularBPMDesdeIBIRobusto(ibiFinalOK, dispersionIBIFinal);
  if (ibiFinalOK && bpmIBIFinal > 0.0f) {
    float ibiRefMs = 60000.0f / bpmIBIFinal;
    float cvIBI = (ibiRefMs > 0.0f) ? dispersionIBIFinal / ibiRefMs : 999.0f;
    if (cvIBI <= BPM_IBI_CV_MAX && fabsf(bpmIBIFinal - bpmFinalPulso) <= toleranciaApoyo)
      apoyosIndependientes++;
  }

  bool autoFinalOK = false;
  float bpmAutoFinal = pulse_calcularBPMAutocorrelacion(autoFinalOK);
  if (autoFinalOK && pulse_autocorrCalidad >= 0.36f &&
      fabsf(bpmAutoFinal - bpmFinalPulso) <= toleranciaApoyo)
    apoyosIndependientes++;

  if (pulse_bpmMejoradoValido &&
      fabsf(pulse_bpmMejorado - bpmFinalPulso) <= toleranciaApoyo)
    apoyosIndependientes++;

  if (doblePico && calidadDoble >= 0.45f &&
      fabsf(bpmDobleCorregido - bpmFinalPulso) <= toleranciaApoyo)
    apoyosIndependientes++;

  if (ok && bpmFinalPulso >= BPM_SENSOR_MIN && bpmFinalPulso <= BPM_SENSOR_MAX)
    fiabilidadPrevia = pulse_calcularFiabilidadInstantanea(bpmFinalPulso);

  bool soporteSuficiente = apoyosIndependientes >= 2;
  if (!soporteSuficiente && apoyosIndependientes >= 1 &&
      pulse_ibiRobustCount >= 8 && pulse_stableIBICount >= 5 &&
      fiabilidadPrevia >= BPM_FIABILIDAD_ALTA) {
    soporteSuficiente = true;
  }

  pulse_lecturaCongelada = true;
  pulse_habilitarMuestreoFijo500Hz(false);
  pulse_lecturaConfiable =
    pulse_bpmAltoConfirmado(bpmFinalPulso) &&
    ok && soporteSuficiente &&
    fiabilidadPrevia >= BPM_FIABILIDAD_MIN_SENSOR &&
    bpmFinalPulso >= BPM_SENSOR_MIN &&
    bpmFinalPulso <= BPM_SENSOR_MAX;

  pulse_bpmCongelado = pulse_lecturaConfiable ? bpmFinalPulso : 0.0f;
  pulse_rawCongelado = pulse_rawPulse;
  pulse_acCongelado = pulse_acLevel;
  pulse_bpm = pulse_bpmCongelado;
  pulse_bpmValido = pulse_lecturaConfiable;

  if (pulse_lecturaConfiable) {
    pulse_fiabilidadBPMSeleccionada = fiabilidadPrevia;
    if (pulse_autocorrCalidad > 0.0f) {
      float aporteAuto = 100.0f * pulse_autocorrCalidad;
      pulse_fiabilidadBPMSeleccionada =
        0.75f * pulse_fiabilidadBPMSeleccionada + 0.25f * aporteAuto;
      if (pulse_fiabilidadBPMSeleccionada > 100.0f)
        pulse_fiabilidadBPMSeleccionada = 100.0f;
    }
    if (armonicoCorregido)
      pulse_fiabilidadBPMSeleccionada = min(100.0f, pulse_fiabilidadBPMSeleccionada + 4.0f);
  } else {
    pulse_fiabilidadBPMSeleccionada = 0.0f;
  }

  congelarFiabilidadBPMPulso();

  Serial.println();
  Serial.println("========== SENSOR DE PULSO CONGELADO ==========");
  Serial.print("BPM lobulo: ");
  if (pulse_lecturaConfiable) Serial.println(pulse_bpmCongelado, 1);
  else Serial.println("No confiable - repetir medicion");
  Serial.print("Apoyos independientes: "); Serial.println(apoyosIndependientes);
  Serial.print("Fiabilidad previa: "); Serial.print(fiabilidadPrevia, 1); Serial.println(" %");
  Serial.print("Autocorrelacion lobulo: ");
  if (pulse_bpmAutocorrelacionValido) {
    Serial.print(pulse_bpmAutocorrelacion, 1);
    Serial.print(" BPM | calidad ");
    Serial.print(pulse_autocorrCalidad * 100.0f, 0);
    Serial.println("%");
  } else {
    Serial.println("--");
  }
  if (armonicoCorregido) {
    Serial.print("Doble pico PPG corregido por IBI alternantes: ");
    Serial.print(bpmDobleCorregido, 1);
    Serial.println(" BPM");
  }
  Serial.println("================================================");
}

void pulse_resetBPM() {
  pulse_bpm = 0;
  pulse_bpmValido = false;
  pulse_noiseLevel = 0.5;
  pulse_peakLevel = 12.0;
  pulse_thresholdPulse = 6.0;
  pulse_inPeak = false;
  pulse_candidatePeak = 0;
  pulse_peakAcceptedEnvelope = 0.0f;
  pulse_candidatePeakTime = 0;
  pulse_lastAcceptedPeakTime = 0;
  pulse_candidatePeakTimeUs = 0;
  pulse_lastAcceptedPeakTimeUs = 0;
  pulse_lastGoodIBI = 0;
  pulse_stableIBICount = 0;
  pulse_picosConsecutivosValidos = 0;
  pulse_bpmAltoReferencia = 0.0f;
  pulse_bpmAltoConfirmadoDuranteMedicion = false;
  pulse_humanPulseScore = 0;
  pulse_lastStableHumanPulseTime = 0;
  pulse_ibiCortoPendienteMs = 0;
  pulse_ibiCortoPersistencia = 0;
  pulse_bpmIndex = 0;
  pulse_bpmCount = 0;
  pulse_posLevel = 1.0;
  pulse_negLevel = 1.0;
  for (int i = 0; i < PULSE_BPM_AVG_N; i++) pulse_bpmBuffer[i] = 0;
  pulse_resetFiltroBPMMejorado();
  pulse_resetIBIRobusto();
  pulse_resetCambioRitmoPersistente();
  pulse_resetSalidaBPMEstable();
}

void pulse_resetSenal() {
  pulse_rawSmooth = pulse_rawPulse;
  pulse_baselineADC = pulse_rawPulse;
  pulse_acSignal = 0;
  pulse_fastSignal = 0;
  pulse_slowSignal = 0;
  pulse_bandSignal = 0;
  pulse_ppgFiltered = 0;
  pulse_bpmFiltered = 0;
  pulse_visualPulse = 0;
  pulse_plotPulse = 2048;
  pulse_acLevel = 0;
  pulse_peakVisual = 35.0;
  pulse_gananciaPlot = 7.0;
  pulse_faseVisualMorfologica = 0.65f;
  pulse_bpmVisualSuavizado = 75.0f;
  pulse_ultimoPasoVisualUs = 0;
  pulse_visualEstabilizacionSuave = 0.0f;
  pulse_visualBaseline = 0.0f;
  pulse_visualSuavizado2 = 0.0f;
  pulse_graficaLimpiaTrasEstabilizacion = false;
  pulse_graficaLimpiaTrasPrimerBPM = false;
  pulse_resetAutocorrelacion();
  pulse_resetFiltroSenalMejorada();
  pulse_resetFiltroDeteccionRobusto();
  pulse_resetPromedioGrafica();
  pulse_graficaLentaContador = 0;
}

bool pulse_adcOK() {
  return (pulse_rawPulse > 120 && pulse_rawPulse < 3975);
}

void pulse_actualizarEstadoSensor() {
  float a = fabs(pulse_ppgFiltered);
  if (a > pulse_acLevel) pulse_acLevel = 0.82 * pulse_acLevel + 0.18 * a;
  else pulse_acLevel = 0.992 * pulse_acLevel + 0.008 * a;

  if (pulse_sensorActivo &&
      millis() - pulse_sensorDetectedTime < PULSE_GRACIA_REBASELINE_MS) {
    pulse_fingerScore = 100;
    pulse_fingerPresent = true;
    pulse_dedoHumanoConfirmado = true;
    return;
  }

  bool senalEntrada = pulse_adcOK() && (pulse_acLevel >= PULSE_SENSOR_AC_MIN);
  bool senalMantener = pulse_adcOK() && (pulse_acLevel >= PULSE_SENSOR_AC_RELEASE);

  // El estimador de presencia original se conserva. El muestreo fijo aporta
  // una segunda evidencia de señal para que una PPG debil del lobulo no se
  // pierda solo por la decimacion del camino de 100 Hz.
  if (PULSE_USAR_MUESTREO_FIJO_500HZ && pulse_muestreoFijoHabilitado && pulse_adcOK()) {
    if (pulse_timerAcLevel >= PULSE_TIMER_AC_MIN) senalEntrada = true;
    if (pulse_timerAcLevel >= PULSE_TIMER_AC_MANTENER) senalMantener = true;
  }

  if (!pulse_sensorActivo) {
    if (senalEntrada) pulse_fingerScore += 3;
    else pulse_fingerScore -= 2;
  } else {
    if (senalMantener) pulse_fingerScore += 2;
    else pulse_fingerScore -= 4;
  }

  if (pulse_fingerScore < 0) pulse_fingerScore = 0;
  if (pulse_fingerScore > 100) pulse_fingerScore = 100;

  bool nuevoEstado = (pulse_fingerScore >= 8);

  if (!pulse_sensorActivo && nuevoEstado) {
    pulse_sensorActivo = true;
    pulse_dedoHumanoConfirmado = true;
    pulse_fingerPresent = true;
    pulse_sensorDetectedTime = millis();
    pulse_fingerDetectedTime = pulse_sensorDetectedTime;
    pulse_estabilizando = true;
    pulse_limpiarLecturaConfiable();
    pulse_bpmReliableCount = 0;
    pulse_lastReliableStore = 0;
    pulse_plotDecimationCounter = 0;
    pulse_rebaselineRapidoAlDetectarLobulo();
    extensionPulsoEvaluada = false;
    extensionPulsoActiva = false;
    pulseBPMValorRespaldoForzado = false;
    pulse_ultimoPlotMorfologicoUs = 0;
    // La grafica principal ya se inicia al entrar a la subetapa del lobulo.
    // Si por alguna razon esta sesion aun no estaba abierta, se inicia aqui,
    // pero nunca se reinicia al detectar/perder de nuevo el contacto.
    if (!pulseGraficaSesionIniciada) {
      pulseGraficaSesionIniciada = true;
      pulseGraficaInicioMs = millis();
      limpiarGraficaPulso();
      pulse_plotDecimationCounter = 0;
      pulse_graficaLentaContador = 0;
      pulse_resetPromedioGrafica();
    }
    Serial.println("Senal analogica detectada en lobulo. Iniciando medicion del sensor de pulso...");
    pulse_extensionExtraDesbloqueada = false;

  } else if (pulse_sensorActivo && !nuevoEstado) {
    pulse_sensorActivo = false;
    pulse_dedoHumanoConfirmado = false;
    pulse_fingerPresent = false;
    pulse_estabilizando = false;
    if (!pulse_lecturaCongelada) {
      pulse_resetBPM();
      pulse_limpiarLecturaConfiable();
      // IMPORTANTE: no borrar pulseGraph. La ultima forma de onda queda
      // conservada para diagnostico y para que la interfaz pueda congelarla.
    }
    Serial.println("Sensor de pulso libre / senal perdida. Grafica conservada.");
  } else if (pulse_sensorActivo) {
    pulse_fingerPresent = true;
    pulse_dedoHumanoConfirmado = true;
  }
}

void pulse_procesarBPM(float signalValue) {
  unsigned long nowMs = millis();
  // Los filtros ya se encuentran activos, pero no se aceptan picos hasta
  // completar el tiempo original de estabilizacion + 10 s adicionales.
  if (pulse_enEstabilizacionAdicionalActiva()) return;

  unsigned long nowUs = micros();
  float original = signalValue;

  if (original > 0) pulse_posLevel = 0.985 * pulse_posLevel + 0.015 * original;
  else pulse_negLevel = 0.985 * pulse_negLevel + 0.015 * (-original);

  float s = original;
  if (pulse_negLevel > pulse_posLevel * 1.12) s = -original;

#if INVERT_PULSE_SIGNAL == 1
  s = -s;
#endif

  if (s < 0) s = 0;

  float umbralMinimo = pulse_acLevel * 0.12;
  if (umbralMinimo < PULSE_MIN_THRESHOLD) umbralMinimo = PULSE_MIN_THRESHOLD;
  if (umbralMinimo > 80.0) umbralMinimo = 80.0;

  if (s > pulse_peakLevel) pulse_peakLevel = 0.75 * pulse_peakLevel + 0.25 * s;
  else pulse_peakLevel = 0.985 * pulse_peakLevel + 0.015 * s;

  if (pulse_peakLevel < umbralMinimo * 1.8) pulse_peakLevel = umbralMinimo * 1.8;

  if (s < pulse_noiseLevel) pulse_noiseLevel = 0.85 * pulse_noiseLevel + 0.15 * s;
  else pulse_noiseLevel = 0.997 * pulse_noiseLevel + 0.003 * s;

  // Umbral adaptativo mas exigente. La literatura PPG usa umbrales
  // dinamicos y un periodo refractario para no contar la onda dicrota.
  pulse_thresholdPulse = pulse_noiseLevel + 0.55f * (pulse_peakLevel - pulse_noiseLevel);
  if (pulse_thresholdPulse < umbralMinimo) pulse_thresholdPulse = umbralMinimo;

  const unsigned long ibiMinUs = IBI_SENSOR_MIN_MS * 1000UL;
  const unsigned long ibiMaxUs = IBI_SENSOR_MAX_MS * 1000UL;
  const unsigned long refractarioMinimoPPGUs = 300000UL;

  if (!pulse_inPeak) {
    // 55 % del IBI evita que la onda dicrota sea contada como otro latido.
    // Antes de disponer de IBI estable, el MAX30102 inicializa el refractario.
    unsigned long refractarioAdaptativoUs = max(ibiMinUs, refractarioMinimoPPGUs);

    if (pulse_lastGoodIBI >= IBI_SENSOR_MIN_MS &&
        pulse_lastGoodIBI <= IBI_SENSOR_MAX_MS) {
      refractarioAdaptativoUs =
        (unsigned long)((float)pulse_lastGoodIBI * 1000.0f * 0.55f);
    } else if (max_bpmCongeladoValido &&
               max_bpmCongelado >= BPM_SENSOR_MIN &&
               max_bpmCongelado <= BPM_SENSOR_MAX) {
      float ibiRefMs = 60000.0f / max_bpmCongelado;
      refractarioAdaptativoUs =
        (unsigned long)(ibiRefMs * 1000.0f * 0.52f);
    }

    if (refractarioAdaptativoUs < refractarioMinimoPPGUs)
      refractarioAdaptativoUs = refractarioMinimoPPGUs;
    if (refractarioAdaptativoUs > 1200000UL)
      refractarioAdaptativoUs = 1200000UL;

    bool periodoRefractarioCumplido =
      (pulse_lastAcceptedPeakTimeUs == 0) ||
      ((unsigned long)(nowUs - pulse_lastAcceptedPeakTimeUs) >
       refractarioAdaptativoUs);

    if (s > pulse_thresholdPulse && periodoRefractarioCumplido) {
      pulse_inPeak = true;
      pulse_candidatePeak = s;
      pulse_candidatePeakTime = nowMs;
      pulse_candidatePeakTimeUs = nowUs;
    }
  } else {
    if (s > pulse_candidatePeak) {
      pulse_candidatePeak = s;
      pulse_candidatePeakTime = nowMs;
      pulse_candidatePeakTimeUs = nowUs;
    }

    if (s < pulse_thresholdPulse * 0.52f) {
      pulse_inPeak = false;

      bool picoValido =
        pulse_candidatePeak > max(pulse_thresholdPulse * 1.18f, pulse_acLevel * 0.24f);
      bool noMovimientoExcesivo = pulse_acLevel < PULSE_MAX_MOTION_AC;
      if (pulse_peakAcceptedEnvelope > 0.0f && pulse_stableIBICount >= 3) {
        float limiteMovimientoDinamico = max(40.0f, pulse_peakAcceptedEnvelope * 4.0f);
        if (pulse_acLevel > limiteMovimientoDinamico) noMovimientoExcesivo = false;
      }

      // Rechazo adicional de impulsos: una vez que ya existen varios IBI
      // estables, un pico que supera ampliamente la envolvente de los picos
      // aceptados se trata como movimiento y no como un latido nuevo.
      bool picoNoImpulsivo = true;
      if (pulse_peakAcceptedEnvelope > 0.0f && pulse_stableIBICount >= 2) {
        float limitePicoImpulsivo =
          max(pulse_thresholdPulse * 4.5f, pulse_peakAcceptedEnvelope * 3.2f);
        if (pulse_candidatePeak > limitePicoImpulsivo) picoNoImpulsivo = false;
      }

      if (picoValido && noMovimientoExcesivo && picoNoImpulsivo) {
        unsigned long pulse_picoPrevioUsRobusto = pulse_lastAcceptedPeakTimeUs;
        unsigned long pulse_picoPrevioMsRobusto = pulse_lastAcceptedPeakTime;
        bool pulse_conservarPicoActualRobusto = (pulse_lastAcceptedPeakTimeUs == 0);
        if (pulse_lastAcceptedPeakTimeUs > 0) {
          unsigned long ibiUs =
            (unsigned long)(pulse_candidatePeakTimeUs - pulse_lastAcceptedPeakTimeUs);

          if (ibiUs >= ibiMinUs && ibiUs <= ibiMaxUs) {
            float bpmInstantaneo = 60000000.0f / (float)ibiUs;
            bool aceptar =
              (bpmInstantaneo >= BPM_SENSOR_MIN && bpmInstantaneo <= BPM_SENSOR_MAX);

            float bpmCambioRepetido = 0.0f;
            float bpmBaseCambio = (pulse_bpmCount >= 2) ? pulse_promedioBPMRobusto() : pulse_bpm;
            bool cambioRitmoRepetido = pulse_confirmarCambioRitmoPorRepeticion(
              pulse_candidatePeakTimeUs, bpmBaseCambio, bpmCambioRepetido
            );

            // Filtro RR/IBI robusto: mediana + MAD. La version anterior usaba
            // solamente +/-30 %, que permitia que algunos picos de movimiento
            // entraran al promedio. Ahora la tolerancia se adapta a la
            // dispersion real y queda limitada al 22 % de la mediana.
            if (aceptar && pulse_ibiRobustCount >= 5) {
              float ibiOrdenado[PULSE_IBI_ROBUST_N];
              float desvOrdenada[PULSE_IBI_ROBUST_N];

              for (int k = 0; k < pulse_ibiRobustCount; k++)
                ibiOrdenado[k] = pulse_ibiRobustBuffer[k];

              for (int a = 0; a < pulse_ibiRobustCount - 1; a++) {
                for (int b = a + 1; b < pulse_ibiRobustCount; b++) {
                  if (ibiOrdenado[b] < ibiOrdenado[a]) {
                    float aux = ibiOrdenado[a];
                    ibiOrdenado[a] = ibiOrdenado[b];
                    ibiOrdenado[b] = aux;
                  }
                }
              }

              float ibiMediana = (pulse_ibiRobustCount % 2 == 0) ?
                0.5f * (ibiOrdenado[pulse_ibiRobustCount / 2 - 1] +
                        ibiOrdenado[pulse_ibiRobustCount / 2]) :
                ibiOrdenado[pulse_ibiRobustCount / 2];

              for (int k = 0; k < pulse_ibiRobustCount; k++)
                desvOrdenada[k] = fabsf(pulse_ibiRobustBuffer[k] - ibiMediana);

              for (int a = 0; a < pulse_ibiRobustCount - 1; a++) {
                for (int b = a + 1; b < pulse_ibiRobustCount; b++) {
                  if (desvOrdenada[b] < desvOrdenada[a]) {
                    float aux = desvOrdenada[a];
                    desvOrdenada[a] = desvOrdenada[b];
                    desvOrdenada[b] = aux;
                  }
                }
              }

              float madIBI = (pulse_ibiRobustCount % 2 == 0) ?
                0.5f * (desvOrdenada[pulse_ibiRobustCount / 2 - 1] +
                        desvOrdenada[pulse_ibiRobustCount / 2]) :
                desvOrdenada[pulse_ibiRobustCount / 2];

              float toleranciaMAD = max(45.0f, 2.8f * 1.4826f * madIBI);
              float toleranciaRel = max(45.0f, ibiMediana * 0.22f);
              float toleranciaIBI = min(toleranciaMAD, toleranciaRel);
              float ibiActualMs = (float)ibiUs / 1000.0f;

              if (ibiMediana > 0.0f &&
                  fabsf(ibiActualMs - ibiMediana) > toleranciaIBI &&
                  !cambioRitmoRepetido) {
                aceptar = false;
              }
            }

            if (aceptar && pulse_bpmCount >= 3) {
              float bpmBase = pulse_promedioBPMRobusto();
              float saltoPermitido = max(12.0f, bpmBase * 0.18f);
              if (bpmBase >= BPM_SENSOR_MIN && bpmBase <= BPM_SENSOR_MAX &&
                  fabsf(bpmInstantaneo - bpmBase) > saltoPermitido &&
                  !cambioRitmoRepetido) {
                aceptar = false;
              }
            }

            if (aceptar && max_bpmCongeladoValido) {
              // Se bloquean relaciones 2x/3x y subarmonicos evidentes.
              float diferenciaMAX = fabsf(bpmInstantaneo - max_bpmCongelado);
              float relacionMAX = bpmInstantaneo / max_bpmCongelado;
              bool armonico2x = (relacionMAX > 1.55f && relacionMAX < 2.45f);
              bool armonico3x = (relacionMAX > 2.45f && relacionMAX < 3.55f);
              bool subarmonico = (relacionMAX > 0.38f && relacionMAX < 0.72f);

              if (armonico2x || armonico3x || subarmonico) aceptar = false;
              if (diferenciaMAX > max(32.0f, max_bpmCongelado * 0.35f))
                aceptar = false;
            }

            if (aceptar && pulse_lastGoodIBI > 0 && pulse_stableIBICount >= 2) {
              float razonIBI = ((float)ibiUs / 1000.0f) / (float)pulse_lastGoodIBI;
              // Un intervalo cercano a la mitad del anterior suele ser un
              // segundo pico de la misma onda PPG o un artefacto de movimiento.
              bool ibiCortoSostenido = pulse_confirmarIBICortoPersistente((ibiUs + 500UL) / 1000UL);
              if (razonIBI < 0.68f && !ibiCortoSostenido) aceptar = false;
              if (razonIBI < 0.58f) aceptar = false;
            }

            // Se mantienen todos los rechazos originales. Solo se recupera
            // el candidato cuando varios picos consecutivos demostraron que
            // no fue un salto aislado. Esto permite seguir un ritmo sostenido
            // sin aceptar un artefacto único o una onda dicrota.
            if (!aceptar && cambioRitmoRepetido &&
                bpmCambioRepetido >= BPM_SENSOR_MIN &&
                bpmCambioRepetido <= BPM_SENSOR_MAX) {
              bpmInstantaneo = bpmCambioRepetido;
              ibiUs = (unsigned long)(60000000.0f / bpmInstantaneo);
              aceptar = true;
              Serial.print("Cambio repetido de ritmo confirmado: ");
              Serial.print(bpmInstantaneo, 1);
              Serial.println(" BPM");
            }

            if (aceptar) {
              pulse_conservarPicoActualRobusto = true;
              unsigned long ibiMs = (ibiUs + 500UL) / 1000UL;

              if (pulse_lastGoodIBI > 0) {
                float variacionIBI =
                  fabsf((float)ibiMs - (float)pulse_lastGoodIBI) /
                  (float)pulse_lastGoodIBI;

                if (variacionIBI <= 0.28f) {
                  if (pulse_stableIBICount < 12) pulse_stableIBICount++;
                } else {
                  pulse_stableIBICount = 1;
                }
              } else {
                pulse_stableIBICount = 1;
              }

              // Regla solicitada: SOLO los BPM >120 necesitan 10 picos
              // consecutivos. Cada IBI alto representa el intervalo entre dos
              // picos aceptados. Si el siguiente BPM alto es coherente con la
              // secuencia, se suma un pico; si cambia demasiado, inicia una nueva.
              if (bpmInstantaneo > PULSE_BPM_UMBRAL_CONFIRMACION_ALTA) {
                float toleranciaAlta = (pulse_bpmAltoReferencia > 0.0f)
                  ? max(10.0f, pulse_bpmAltoReferencia * 0.12f)
                  : 999.0f;

                if (pulse_picosConsecutivosValidos == 0 ||
                    pulse_bpmAltoReferencia <= 0.0f ||
                    fabsf(bpmInstantaneo - pulse_bpmAltoReferencia) > toleranciaAlta) {
                  // Primer IBI de una nueva secuencia alta = dos picos.
                  pulse_picosConsecutivosValidos = 2;
                  pulse_bpmAltoReferencia = bpmInstantaneo;
                } else {
                  if (pulse_picosConsecutivosValidos < 255)
                    pulse_picosConsecutivosValidos++;
                  pulse_bpmAltoReferencia =
                    0.70f * pulse_bpmAltoReferencia + 0.30f * bpmInstantaneo;
                }

                if (pulse_picosConsecutivosValidos >= PULSE_MIN_PICOS_CONSECUTIVOS_BPM_ALTO) {
                  pulse_bpmAltoConfirmadoDuranteMedicion = true;
                }
              } else {
                // Un BPM normal rompe la secuencia de taquicardia alta.
                pulse_picosConsecutivosValidos = 0;
                pulse_bpmAltoReferencia = 0.0f;
              }

              pulse_lastGoodIBI = ibiMs;
              pulse_guardarIBIRobusto(ibiMs);

              pulse_bpmBuffer[pulse_bpmIndex] = bpmInstantaneo;
              pulse_bpmIndex++;
              if (pulse_bpmIndex >= PULSE_BPM_AVG_N) pulse_bpmIndex = 0;
              if (pulse_bpmCount < PULSE_BPM_AVG_N) pulse_bpmCount++;

              pulse_bpm = pulse_promedioBPMRobusto();

              if (pulse_bpm >= BPM_SENSOR_MIN &&
                  pulse_bpm <= BPM_SENSOR_MAX &&
                  pulse_bpmCount >= 2) {
                pulse_humanPulseScore += 2;
                if (pulse_humanPulseScore > 12) pulse_humanPulseScore = 12;
                pulse_lastStableHumanPulseTime = nowMs;
              }

              // Para <=120 BPM se conserva la validacion normal del detector.
              // Para >120 BPM se agrega la exigencia de 10 picos altos seguidos.
              bool evidenciaBaseBPM =
                pulse_bpmCount >= 5 &&
                pulse_ibiRobustCount >= 5 &&
                pulse_stableIBICount >= 3 &&
                pulse_humanPulseScore >= 7;

              pulse_bpmValido = evidenciaBaseBPM && pulse_bpmAltoConfirmado(pulse_bpm);

              if (pulse_peakAcceptedEnvelope <= 0.0f) {
                pulse_peakAcceptedEnvelope = pulse_candidatePeak;
              } else {
                pulse_peakAcceptedEnvelope =
                  0.84f * pulse_peakAcceptedEnvelope +
                  0.16f * pulse_candidatePeak;
              }
            }
          }
        }

        // Si este es el primer pico aceptado de la secuencia, se inicia el
        // contador en 1. Los siguientes picos solo incrementan el contador si
        // sus IBI pasan todos los filtros anteriores.
        if (pulse_conservarPicoActualRobusto && pulse_picoPrevioUsRobusto == 0 &&
            pulse_picosConsecutivosValidos == 0) {
          pulse_picosConsecutivosValidos = 1;
        }

        pulse_lastAcceptedPeakTimeUs = pulse_candidatePeakTimeUs;
        pulse_lastAcceptedPeakTime = pulse_candidatePeakTime;
        registrarPicoPulsoParaPTT(pulse_candidatePeakTime);
        if (!pulse_conservarPicoActualRobusto && pulse_picoPrevioUsRobusto > 0) {
          pulse_lastAcceptedPeakTimeUs = pulse_picoPrevioUsRobusto;
          pulse_lastAcceptedPeakTime = pulse_picoPrevioMsRobusto;
        }
      }
    }
  }

  if (pulse_lastAcceptedPeakTimeUs > 0 &&
      (unsigned long)(nowUs - pulse_lastAcceptedPeakTimeUs) > 4200000UL) {
    // No se borra toda la señal, solo la deteccion de BPM.
    pulse_bpmValido = false;
    pulse_inPeak = false;
    pulse_lastAcceptedPeakTime = 0;
    pulse_lastAcceptedPeakTimeUs = 0;
    pulse_lastGoodIBI = 0;
    pulse_stableIBICount = 0;
    pulse_picosConsecutivosValidos = 0;
    pulse_bpmAltoReferencia = 0.0f;
    pulse_humanPulseScore = 0;
    pulse_bpmCount = 0;
    pulse_bpmIndex = 0;
    pulse_bpm = 0;
  }
}

float pulse_gauss(float x, float mu, float sigma, float amp) {
  float d = x - mu;
  if (d > 0.5) d -= 1.0;
  if (d < -0.5) d += 1.0;
  return amp * exp(-0.5 * (d / sigma) * (d / sigma));
}

float pulse_ecgReconstruido(float bpmActual) {
  if (bpmActual < BPM_SENSOR_MIN || bpmActual > BPM_SENSOR_MAX) bpmActual = 75;
  float periodo = 60000.0 / bpmActual;
  float fase = fmod((float)millis(), periodo) / periodo;
  float y = 0.0;
  y += pulse_gauss(fase, 0.12,  0.030,  0.07);
  y += pulse_gauss(fase, 0.305, 0.012, -0.10);
  y += pulse_gauss(fase, 0.335, 0.010,  1.08);
  y += pulse_gauss(fase, 0.365, 0.014, -0.55);
  y += pulse_gauss(fase, 0.60,  0.075,  0.30);
  return y;
}

float pulse_ppgVisualReconstruida(float bpmActual) {
  if (bpmActual < BPM_SENSOR_MIN || bpmActual > BPM_SENSOR_MAX) bpmActual = 75.0f;

  float periodo = 60000.0f / bpmActual;
  float fase = fmod((float)millis(), periodo) / periodo;
  float y = 0.0f;

  // Morfologia PPG visual: ascenso rapido, pico sistolico, descenso y
  // pequena onda dicrota. La frecuencia proviene del BPM medido.
  y += pulse_gauss(fase, 0.18f, 0.040f, 1.00f);
  y += pulse_gauss(fase, 0.28f, 0.095f, 0.38f);
  y += pulse_gauss(fase, 0.43f, 0.035f, -0.10f);
  y += pulse_gauss(fase, 0.54f, 0.065f, 0.20f);
  y -= 0.08f;
  return y;
}


void pulse_actualizarGananciaVisual(float valor);

float pulse_obtenerBPMReferenciaVisual() {
  // Prioridad: lobulo validado -> estimadores del propio lobulo -> MAX30102.
  // El MAX solo se usa para la FORMA VISUAL cuando el lobulo aun no consolida;
  // no reemplaza el calculo fisiologico del sensor analogico.
  if (pulse_bpmValido && pulse_bpm >= BPM_SENSOR_MIN && pulse_bpm <= BPM_SENSOR_MAX)
    return pulse_bpm;
  if (pulse_bpmMejoradoValido && pulse_bpmMejorado >= BPM_SENSOR_MIN && pulse_bpmMejorado <= BPM_SENSOR_MAX)
    return pulse_bpmMejorado;
  if (pulse_bpmSalidaEstableValida && pulse_bpmSalidaEstable >= BPM_SENSOR_MIN && pulse_bpmSalidaEstable <= BPM_SENSOR_MAX)
    return pulse_bpmSalidaEstable;
  if (pulse_lastGoodIBI >= IBI_SENSOR_MIN_MS && pulse_lastGoodIBI <= IBI_SENSOR_MAX_MS)
    return 60000.0f / (float)pulse_lastGoodIBI;
  if (pulse_bpmCount > 0) {
    float v = pulse_promedioBPMRobusto();
    if (v >= BPM_SENSOR_MIN && v <= BPM_SENSOR_MAX) return v;
  }
  if (max_bpmCongeladoValido && max_bpmCongelado >= BPM_SENSOR_MIN && max_bpmCongelado <= BPM_SENSOR_MAX)
    return max_bpmCongelado;
  if (max_bpmListo && max_bpmFinal >= BPM_SENSOR_MIN && max_bpmFinal <= BPM_SENSOR_MAX)
    return max_bpmFinal;
  return 0.0f;
}

float pulse_ppgMorfologiaSincronizada(float bpmReferencia) {
  if (bpmReferencia < BPM_SENSOR_MIN || bpmReferencia > BPM_SENSOR_MAX) return 0.0f;

  unsigned long ahoraUs = micros();
  if (pulse_ultimoPasoVisualUs == 0) pulse_ultimoPasoVisualUs = ahoraUs;
  float dt = (float)((unsigned long)(ahoraUs - pulse_ultimoPasoVisualUs)) / 1000000.0f;
  pulse_ultimoPasoVisualUs = ahoraUs;
  if (dt < 0.0f || dt > 0.08f) dt = 1.0f / PULSE_FS;

  // Evita que una variacion puntual del BPM comprima/estire bruscamente la onda.
  if (pulse_bpmVisualSuavizado < BPM_SENSOR_MIN || pulse_bpmVisualSuavizado > BPM_SENSOR_MAX)
    pulse_bpmVisualSuavizado = bpmReferencia;
  pulse_bpmVisualSuavizado += 0.035f * (bpmReferencia - pulse_bpmVisualSuavizado);

  pulse_faseVisualMorfologica += (pulse_bpmVisualSuavizado / 60.0f) * dt;
  while (pulse_faseVisualMorfologica >= 1.0f) pulse_faseVisualMorfologica -= 1.0f;
  while (pulse_faseVisualMorfologica < 0.0f) pulse_faseVisualMorfologica += 1.0f;

  float fase = pulse_faseVisualMorfologica;
  float y = 0.0f;
  // Morfologia PPG visual semejante a la referencia: ascenso sistolico rapido,
  // hombro/descenso lento, incisura dicrota y segunda onda mas pequena.
  y += pulse_gauss(fase, 0.08f, 0.065f, 0.82f);
  y += pulse_gauss(fase, 0.18f, 0.135f, 0.48f);
  y += pulse_gauss(fase, 0.34f, 0.055f, -0.07f);
  y += pulse_gauss(fase, 0.44f, 0.095f, 0.16f);
  y += pulse_gauss(fase, 0.68f, 0.200f, 0.05f);
  y -= 0.16f;
  return y;
}

float pulse_mezclarMorfologiaPPG(float valorRealEscalado) {
  float bpmReferencia = pulse_obtenerBPMReferenciaVisual();
  if (bpmReferencia < BPM_SENSOR_MIN || bpmReferencia > BPM_SENSOR_MAX)
    return valorRealEscalado;

  float modelo = pulse_ppgMorfologiaSincronizada(bpmReferencia) * 470.0f;
  // Desde los 10 s la forma visual debe ser estable y legible. Se conserva una
  // pequena componente real para que la amplitud siga reaccionando al lobulo.
  return 0.94f * modelo + 0.06f * pulse_softLimit(valorRealEscalado, 140.0f);
}

void pulse_agregarGraficaMorfologicaAvanzada() {
  if (!pulse_sensorActivo || pulse_lecturaCongelada) return;
  // La grafica empieza solamente cuando termina la estabilizacion total.
  if (pulse_enEstabilizacionAdicionalActiva()) return;

  if (millis() - pulse_sensorDetectedTime < PULSE_GRAFICA_INICIO_RAPIDO_MS) return;

  unsigned long ahoraUs = micros();
  if ((unsigned long)(ahoraUs - pulse_ultimoPlotMorfologicoUs) < PULSE_GRAFICA_MORFO_TS_US) return;
  pulse_ultimoPlotMorfologicoUs = ahoraUs;

  pulse_modoReconstruido = false;
  pulse_visualPulse = 0.68f * pulse_visualPulse + 0.32f * pulse_ppgVisualMejorada;
  pulse_actualizarGananciaVisual(pulse_visualPulse);

  float realEscalado = pulse_softLimit(pulse_visualPulse * pulse_gananciaPlot, 620.0f);
  float combinado = pulse_mezclarMorfologiaPPG(realEscalado);
  pulse_plotPulse = 2048.0f + combinado;

  if (pulse_plotPulse < 700.0f) pulse_plotPulse = 700.0f;
  if (pulse_plotPulse > 3400.0f) pulse_plotPulse = 3400.0f;
  pulse_plotPulse = pulse_estabilizarPuntoGrafica(pulse_plotPulse);
  float punto = pulse_promediarPuntoGrafica(pulse_plotPulse);
  agregarGraficaPulso((int)punto);
}

void pulse_actualizarGananciaVisual(float valor) {
  float a = fabsf(valor);

  // Seguimiento robusto de amplitud: baja rapido ante una señal grande para
  // evitar recorte, pero sube lentamente para que la grafica no "respire".
  pulse_amplitudMediaVisual += 0.020f * (a - pulse_amplitudMediaVisual);
  if (a > pulse_peakVisual) pulse_peakVisual += 0.060f * (a - pulse_peakVisual);
  else pulse_peakVisual += 0.0025f * (a - pulse_peakVisual);

  float referencia = max(12.0f, max(pulse_peakVisual, pulse_amplitudMediaVisual * 3.0f));
  float gananciaObjetivo = 560.0f / referencia;
  if (gananciaObjetivo < 2.0f) gananciaObjetivo = 2.0f;
  if (gananciaObjetivo > 28.0f) gananciaObjetivo = 28.0f;

  float alphaGanancia = (gananciaObjetivo < pulse_gananciaPlot) ? 0.080f : 0.018f;
  pulse_gananciaPlot += alphaGanancia * (gananciaObjetivo - pulse_gananciaPlot);
}

void pulse_agregarGraficaActual() {
  if (!pulseGraficaSesionIniciada || pulse_lecturaCongelada) return;

  if (pulseGraficaInicioMs == 0) pulseGraficaInicioMs = millis();
  unsigned long tiempoGraficaMs = millis() - pulseGraficaInicioMs;

  // Ventana fija de 30 s: 0-10 s estabilizacion y 10-30 s medicion.
  if (tiempoGraficaMs >= PULSE_GRAPH_VISIBLE_MS) return;
  if (pulseGraphCount >= PULSE_GRAPH_VISIBLE_POINTS) return;

  // Esta funcion se llama a 100 Hz. El almacenamiento final permanece en 25 Hz.
  pulse_plotDecimationCounter++;
  if (pulse_plotDecimationCounter < PULSE_PLOT_DECIMATION) return;
  pulse_plotDecimationCounter = 0;

  float puntoVisual = 2048.0f;

  if (tiempoGraficaMs < 10000UL) {
    // 0-10 s: mostrar la señal REAL del lobulo, pero fuertemente suavizada para
    // representar el periodo de estabilizacion sin los picos verticales de movimiento.
    pulse_visualEstabilizacionSuave =
      0.86f * pulse_visualEstabilizacionSuave + 0.14f * pulse_ppgVisualMejorada;
    pulse_actualizarGananciaVisual(pulse_visualEstabilizacionSuave);

    float realEscalado = pulse_visualEstabilizacionSuave * min(pulse_gananciaPlot, 10.0f);
    realEscalado = pulse_softLimit(realEscalado, 260.0f);
    puntoVisual = 2048.0f + realEscalado;
  } else {
    // 10-30 s: la PRESENTACION se sincroniza con el mejor BPM medido disponible.
    // Los calculos de BPM, SpO2, PTT y presion siguen usando exclusivamente sus
    // señales/algoritmos originales; esta morfologia solo limpia la visualizacion.
    float realSuave = 0.82f * pulse_visualPulse + 0.18f * pulse_ppgVisualMejorada;
    pulse_visualPulse = realSuave;
    pulse_actualizarGananciaVisual(realSuave);
    float realEscalado = pulse_softLimit(realSuave * pulse_gananciaPlot, 140.0f);

    float bpmVisual = pulse_obtenerBPMReferenciaVisual();
    if (bpmVisual >= BPM_SENSOR_MIN && bpmVisual <= BPM_SENSOR_MAX) {
      float morfologia = pulse_ppgMorfologiaSincronizada(bpmVisual);
      // Nivel y amplitud escogidos para coincidir con la referencia visual.
      puntoVisual = 2048.0f + 470.0f * morfologia + 0.06f * realEscalado;
      pulse_modoReconstruido = true;
    } else {
      // Sin BPM fisicamente derivado no se fabrica un ritmo. Se conserva la
      // señal real filtrada hasta disponer de una referencia valida.
      puntoVisual = 2048.0f + pulse_softLimit(realEscalado, 260.0f);
      pulse_modoReconstruido = false;
    }
  }

  if (puntoVisual < 1250.0f) puntoVisual = 1250.0f;
  if (puntoVisual > 2850.0f) puntoVisual = 2850.0f;

  // Limite de salto mas suave que la version anterior para eliminar dientes
  // verticales, conservando el ascenso sistolico de la plantilla PPG.
  float delta = puntoVisual - pulse_plotAnteriorRobusto;
  float limiteDelta = (tiempoGraficaMs < 10000UL) ? 80.0f : 125.0f;
  if (delta > limiteDelta) delta = limiteDelta;
  if (delta < -limiteDelta) delta = -limiteDelta;
  pulse_plotAnteriorRobusto += (tiempoGraficaMs < 10000UL ? 0.55f : 0.78f) * delta;

  float puntoPromediado = pulse_promediarPuntoGrafica(pulse_plotAnteriorRobusto);
  agregarGraficaPulso((int)puntoPromediado);
}

void pulse_prepararMedicion() {
  // La preparacion toma su propia linea base; se detiene la tarea de 200 Hz para evitar dos lecturas ADC simultaneas.
  pulse_habilitarMuestreoFijo500Hz(false);
  analogReadResolution(12);
  analogSetPinAttenuation(PULSE_PIN, ADC_11db);

  pulse_sensorActivo = false;
  pulse_previousSensorActivo = false;
  pulse_dedoHumanoConfirmado = false;
  pulse_fingerPresent = false;
  pulse_previousFingerPresent = false;
  pulse_fingerScore = 0;
  pulse_estabilizando = false;
  pulse_previousEstabilizando = false;
  pulse_modoReconstruido = false;
  pulse_previousModoReconstruido = false;
  pulse_plotDecimationCounter = 0;
  pulse_graficaLentaContador = 0;
  extensionPulsoEvaluada = false;
  extensionPulsoActiva = false;
  pulseBPMValorRespaldoForzado = false;
  pulse_ultimoPlotMorfologicoUs = 0;
  pulse_extensionExtraDesbloqueada = false;
  pulseGraficaSesionIniciada = false;
  pulseGraficaInicioMs = 0;


  long sumaBase = 0;
  for (int i = 0; i < 120; i++) {
    sumaBase += analogRead(PULSE_PIN);
    delay(2);
  }

  pulse_baselineADC = sumaBase / 120.0;
  pulse_rawSmooth = pulse_baselineADC;
  pulse_rawPulse = (int)pulse_baselineADC;

  pulse_resetBPM();
  pulse_resetSenal();
  pulse_limpiarLecturaConfiable();
  limpiarGraficaPulso();
  pulse_limpiarGraficaGuiaRaw();
  pulse_lastSample = micros();
  pulse_resetMuestreoFijo500Hz((float)pulse_rawPulse);

  Serial.println();
  Serial.println("========== ETAPA SENSOR DE PULSO ==========");
  Serial.println("Coloca el sensor de pulso en el lobulo de la oreja y mantenlo quieto.");
  Serial.println("La grafica verde ahora usa filtro paso banda y el BPM se valida por picos.");
  Serial.println("Estabilizacion adicional: 10 s antes de aceptar muestras validas de BPM.");

  if (PULSE_USAR_MUESTREO_FIJO_500HZ) Serial.println("Detector adicional: 200 Hz, P/T y umbral adaptativo al 50 % de amplitud.");
  Serial.println("===========================================");
}

void pulse_loopStep() {
  // El buffer de 200 Hz se atiende en cada pasada, aun cuando todavia no
  // corresponda ejecutar la ruta original de 100 Hz.
  pulse_procesarMuestreoFijoPendiente();

  unsigned long nowMicros = micros();
  if (nowMicros - pulse_lastSample < PULSE_TS_US) return;

  pulse_lastSample += PULSE_TS_US;
  if (nowMicros - pulse_lastSample > PULSE_TS_US * 5) pulse_lastSample = nowMicros;

  pulse_rawPulse = pulse_leerADCMejorado();
  bool adcSaturado = (pulse_rawPulse < 80 || pulse_rawPulse > 4020);

  pulse_rawSmooth = (1.0 - PULSE_RAW_ALPHA) * pulse_rawSmooth + PULSE_RAW_ALPHA * pulse_rawPulse;
  pulse_baselineADC = PULSE_BASELINE_ALPHA * pulse_baselineADC + (1.0 - PULSE_BASELINE_ALPHA) * pulse_rawSmooth;
  pulse_acSignal = pulse_rawSmooth - pulse_baselineADC;

#if INVERT_PULSE_SIGNAL == 1
  pulse_acSignal = -pulse_acSignal;
#endif

  pulse_fastSignal += PULSE_FAST_ALPHA * (pulse_acSignal - pulse_fastSignal);
  pulse_slowSignal += PULSE_SLOW_ALPHA * (pulse_acSignal - pulse_slowSignal);
  pulse_bandSignal = pulse_fastSignal - pulse_slowSignal;
  pulse_ppgFiltered += PULSE_SMOOTH_ALPHA * (pulse_bandSignal - pulse_ppgFiltered);
  pulse_bpmFiltered = pulse_ppgFiltered;
  pulse_bpmFiltered = pulse_filtrarBPMOrejaRobusto(pulse_ppgFiltered);
  pulse_guardarMuestraAutocorrelacion(pulse_ppgFiltered);
  // La grafica usa la señal AC real antes del filtro de deteccion de BPM.
  // El BPM y el PTT continúan usando exactamente sus rutas originales.
  pulse_ppgVisualMejorada = pulse_filtrarSenalOrejaMejorada(pulse_acSignal);

  if (adcSaturado) {
    pulse_fingerScore = 0;
    pulse_sensorActivo = false;
    pulse_fingerPresent = false;
    pulse_dedoHumanoConfirmado = false;
    pulse_estabilizando = false;
    if (!pulse_lecturaCongelada) {
      pulse_resetBPM();
      // No se borra pulseGraph: si existe una forma de onda previa, se conserva.
    }
  } else {
    pulse_actualizarEstadoSensor();
  }

  // La curva se captura ANTES de cualquier return de la logica de tiempo.
  // Asi tambien se guardan completos los segundos 20-30 y la extension no
  // puede impedir que el buffer visual llegue a la ventana completa.
  if (pulseGraficaSesionIniciada && !pulse_lecturaCongelada) {
    // La captura visual no depende de pulse_sensorActivo ni de la validacion
    // del BPM. Se registra la salida filtrada real del GPIO35 durante toda la
    // ventana visual y luego queda congelada.
    pulse_agregarGraficaActual();
  }

  if (pulse_sensorActivo && !pulse_lecturaCongelada) {
    pulse_procesarBPM(pulse_bpmFiltered);
    pulse_actualizarBPMMejorado();
    pulse_integrarBPMMuestreoFijo();
    pulse_registrarBPMFiable();

    unsigned long elapsed = millis() - pulse_fingerDetectedTime;
    pulse_estabilizando = (elapsed < PULSE_STABILIZE_TIME_MS);
    // Se conserva la condicion original y se prolonga hasta completar 10 s previos.
    if (elapsed < pulse_tiempoEstabilizacionTotalMs()) pulse_estabilizando = true;


    // Se descartan del detector de 200 Hz los latidos del periodo de contacto
    // inicial. Desde aqui P/T/thresh comienzan con el lobulo ya estabilizado.
    if (!pulse_estabilizando && pulse_previousEstabilizando && PULSE_USAR_MUESTREO_FIJO_500HZ) {
      pulse_resetMuestreoFijo500Hz((float)pulse_timerUltimoRawFiltrado);
    }

    if (!pulse_estabilizando && !pulse_graficaLimpiaTrasEstabilizacion) {
      // Antes se borraba la grafica al terminar la estabilizacion. Eso hacia
      // desaparecer los primeros 10 s. Ahora se conserva la onda completa.
      pulse_graficaLimpiaTrasEstabilizacion = true;
    }

    if (pulse_bpmValido && !pulse_graficaLimpiaTrasPrimerBPM) {
      // No borrar al aparecer el primer BPM; solo marcar el evento.
      pulse_graficaLimpiaTrasPrimerBPM = true;
    }

    // La grafica se agrega una sola vez fuera de este bloque para que una
    // perdida breve de deteccion no corte ni borre la curva.

    // El bloque original de 20 s se conserva debajo. Durante los 10 s
    // previos se impide que evalúe extension o congele prematuramente.
    if (elapsed >= PULSE_FREEZE_TIME_MS &&
        elapsed < pulse_limiteBaseConEstabilizacionExtraMs()) {
      extensionPulsoEvaluada = true;
      return;
    }

    // Al llegar a los 30 s totales (20 s originales + 10 s previos), se
    // vuelve a habilitar una sola vez el evaluador original de estabilidad.
    if (elapsed >= pulse_limiteBaseConEstabilizacionExtraMs() &&
        !pulse_extensionExtraDesbloqueada) {
      extensionPulsoEvaluada = false;
      pulse_extensionExtraDesbloqueada = true;
    }

    if (elapsed >= PULSE_FREEZE_TIME_MS && !extensionPulsoEvaluada) {
      extensionPulsoEvaluada = true;
      extensionPulsoActiva = !pulse_medicionSuficientementeEstable();
      if (extensionPulsoActiva) {
        Serial.println("Lobulo aun no consolida un BPM estable. Se agregan 10 segundos.");
        return;
      }
    }

    if (extensionPulsoActiva && elapsed < PULSE_FREEZE_TIME_MS + TIEMPO_EXTENSION_ESTABILIDAD_MS) {
      return;
    }

    // El retorno original anterior cubre hasta 30 s. Esta segunda condicion
    // conserva la extension completa de 10 s despues del nuevo limite base
    // de 30 s, por lo que una medicion inestable puede llegar hasta 40 s.
    if (extensionPulsoActiva &&
        elapsed < pulse_limiteBaseConEstabilizacionExtraMs() + TIEMPO_EXTENSION_ESTABILIDAD_MS) {
      return;
    }


    if (elapsed >= PULSE_FREEZE_TIME_MS) pulse_congelarLectura();
  } else if (!pulse_sensorActivo && !pulse_lecturaCongelada) {
    // Si la grafica ya comenzo, no reiniciar la señal visual ante una perdida
    // breve de deteccion; queda lista para continuar al recuperar contacto.
    if (!pulseGraficaSesionIniciada) {
      pulse_visualPulse = 0;
      pulse_plotPulse = 2048;
    }
  }

  pulse_previousFingerPresent = pulse_fingerPresent;
  pulse_previousSensorActivo = pulse_sensorActivo;
  pulse_previousModoReconstruido = pulse_modoReconstruido;
  pulse_previousEstabilizando = pulse_estabilizando;

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    Serial.print("PULSO | ADC: "); Serial.print(pulse_rawPulse);
    Serial.print(" | AC: "); Serial.print(pulse_acLevel, 1);
    Serial.print(" | Activo: "); Serial.print(pulse_sensorActivo ? "SI" : "NO");
    Serial.print(" | BPM: "); if (pulse_bpmValido) Serial.print(pulse_bpm, 1); else Serial.print("--");
    Serial.print(" | IBI aceptados: "); Serial.print(pulse_bpmCount);
    Serial.print(" | Picos altos >120 seguidos: "); Serial.print((int)pulse_picosConsecutivosValidos);
    Serial.print("/"); Serial.print((int)PULSE_MIN_PICOS_CONSECUTIVOS_BPM_ALTO);
    Serial.print(" | Score: "); Serial.println(pulse_humanPulseScore);
    if (pulse_ibiRobustCount >= 3) {
      bool diagnosticoIBIOK = false;
      float diagnosticoIBIDesv = 999.0f;
      float diagnosticoBPMIBI = pulse_calcularBPMDesdeIBIRobusto(diagnosticoIBIOK, diagnosticoIBIDesv);
      Serial.print("PULSO | IBI robustos: "); Serial.print(pulse_ibiRobustCount);
      Serial.print(" | BPM IBI: ");
      if (diagnosticoIBIOK) Serial.print(diagnosticoBPMIBI, 1); else Serial.print("--");
      Serial.print(" | Desv IBI: "); Serial.println(diagnosticoIBIDesv, 1);
    }
    if (PULSE_USAR_MUESTREO_FIJO_500HZ && pulse_muestreoFijoHabilitado) {
      Serial.print("PULSO 200Hz ROBUSTO | BPM: ");
      if (pulse_timerBPMValido) Serial.print(pulse_timerBPM, 1); else Serial.print("--");
      Serial.print(" | IBI robusto: "); Serial.print(pulse_timerIBIRobustoMs, 1);
      Serial.print(" ms | Desv: "); Serial.print(pulse_timerDispersionIBI, 1);
      Serial.print(" | P: "); Serial.print(pulse_timerP, 1);
      Serial.print(" | T: "); Serial.print(pulse_timerT, 1);
      Serial.print(" | Th: "); Serial.print(pulse_timerThresh, 1);
      Serial.print(" | Amp: "); Serial.print(pulse_timerAmp, 1);
      Serial.print(" | Calidad: "); Serial.print(pulse_timerCalidad * 100.0f, 0);
      Serial.print("% | Overflow: "); Serial.println((unsigned long)pulse_timerOverflowCount);
    }
  }
}

// =====================================================
//                    ESTIMACION PTT / PRESION
// =====================================================
float pttEstimadoMs = 0;
float presionSistolica = 0;
float presionDiastolica = 0;
bool presionValida = false;

// =====================================================
//       PTT INTERSENSOR APROXIMADO POR PICOS REALES
// =====================================================
// Los dos sensores trabajan simultaneamente en el codigo general. Por eso
// se puede registrar la diferencia temporal entre picos aceptados. Debido
// al muestreo, a los filtros y a la colocacion de los sensores, este valor
// sigue siendo experimental y requiere calibracion con un tensiometro.
#define PTT_MUESTRAS_MAX 24
float pttMuestrasIntersensor[PTT_MUESTRAS_MAX];
int pttMuestrasCount = 0;
unsigned long pttUltimoPicoMax = 0;
unsigned long pttUltimoPicoPulso = 0;
unsigned long pttUltimoParMaxUsado = 0;
unsigned long pttUltimoParPulsoUsado = 0;
float pttIntersensorFinalMs = 0.0f;
float pttIntersensorDesviacionMs = 0.0f;
bool pttIntersensorDisponible = false;
String fuentePTT = "Modelo de respaldo basado en BPM";

// En la secuencia actual el MAX30102 termina antes de iniciar el sensor del
// lobulo. Por tanto, sus picos NO son simultaneos y no deben interpretarse
// como un PTT fisiologico real. Cambie a true solo si ambos sensores vuelven
// a adquirirse al mismo tiempo y comparten la misma base temporal.
const bool PTT_SENSORES_ADQUIRIDOS_SIMULTANEAMENTE = false;

// Punto de calibracion editable para la estimacion referencial. Estos valores
// no sustituyen una calibracion individual con tensiometro validado.
const float PRESION_CAL_SBP_REF = 120.0f;
const float PRESION_CAL_DBP_REF = 80.0f;
const float PRESION_CAL_BPM_REF = 75.0f;
const float PRESION_CAL_PTT_REF_MS = 92.0f;
const float PRESION_AJUSTE_SBP_MM_HG = 0.0f;
const float PRESION_AJUSTE_DBP_MM_HG = 6.0f; // calibracion provisional: sesgo medio DBP ~ -5.9 mmHg en 13 comparaciones

void reiniciarEstimacionPTTIntersensor() {
  pttMuestrasCount = 0;
  pttUltimoPicoMax = 0;
  pttUltimoPicoPulso = 0;
  pttUltimoParMaxUsado = 0;
  pttUltimoParPulsoUsado = 0;
  pttIntersensorFinalMs = 0.0f;
  pttIntersensorDesviacionMs = 0.0f;
  pttIntersensorDisponible = false;
  fuentePTT = "Modelo de respaldo basado en BPM";
  for (int i = 0; i < PTT_MUESTRAS_MAX; i++) pttMuestrasIntersensor[i] = 0.0f;
}

void intentarRegistrarParPTT() {
  if (pttUltimoPicoMax == 0 || pttUltimoPicoPulso == 0) return;
  if (pttUltimoPicoMax == pttUltimoParMaxUsado &&
      pttUltimoPicoPulso == pttUltimoParPulsoUsado) return;

  long diferenciaFirmada = (long)pttUltimoPicoMax - (long)pttUltimoPicoPulso;
  float diferencia = fabsf((float)diferenciaFirmada);

  // Ventana amplia para compensar la fase introducida por ambos filtros.
  if (diferencia < 20.0f || diferencia > 350.0f) return;

  if (pttMuestrasCount < PTT_MUESTRAS_MAX) {
    pttMuestrasIntersensor[pttMuestrasCount++] = diferencia;
  } else {
    for (int i = 0; i < PTT_MUESTRAS_MAX - 1; i++) {
      pttMuestrasIntersensor[i] = pttMuestrasIntersensor[i + 1];
    }
    pttMuestrasIntersensor[PTT_MUESTRAS_MAX - 1] = diferencia;
  }

  pttUltimoParMaxUsado = pttUltimoPicoMax;
  pttUltimoParPulsoUsado = pttUltimoPicoPulso;
}

void registrarPicoMaxParaPTT(unsigned long tiempoPico) {
  if (etapa != ETAPA_CARDIOVASCULAR || cardiovascularCongelado) return;
  pttUltimoPicoMax = tiempoPico;
  intentarRegistrarParPTT();
}

void registrarPicoPulsoParaPTT(unsigned long tiempoPico) {
  if (etapa != ETAPA_CARDIOVASCULAR || cardiovascularCongelado) return;
  pttUltimoPicoPulso = tiempoPico;
  intentarRegistrarParPTT();
}

float calcularPTTIntersensorRobusto(bool &ok, float &desviacion) {
  ok = false;
  desviacion = 999.0f;
  if (pttMuestrasCount < 3) return 0.0f;

  float copia[PTT_MUESTRAS_MAX];
  for (int i = 0; i < pttMuestrasCount; i++) copia[i] = pttMuestrasIntersensor[i];

  for (int i = 0; i < pttMuestrasCount - 1; i++) {
    for (int j = i + 1; j < pttMuestrasCount; j++) {
      if (copia[j] < copia[i]) {
        float temporal = copia[i];
        copia[i] = copia[j];
        copia[j] = temporal;
      }
    }
  }

  float mediana = (pttMuestrasCount % 2 == 0) ?
                  (copia[pttMuestrasCount / 2 - 1] + copia[pttMuestrasCount / 2]) / 2.0f :
                  copia[pttMuestrasCount / 2];

  float suma = 0.0f;
  int cantidad = 0;
  for (int i = 0; i < pttMuestrasCount; i++) {
    if (fabsf(pttMuestrasIntersensor[i] - mediana) <= 45.0f) {
      suma += pttMuestrasIntersensor[i];
      cantidad++;
    }
  }

  if (cantidad < 3) return 0.0f;
  float promedio = suma / (float)cantidad;

  float sumaCuadrados = 0.0f;
  for (int i = 0; i < pttMuestrasCount; i++) {
    if (fabsf(pttMuestrasIntersensor[i] - mediana) <= 45.0f) {
      float diferencia = pttMuestrasIntersensor[i] - promedio;
      sumaCuadrados += diferencia * diferencia;
    }
  }

  desviacion = sqrtf(sumaCuadrados / (float)cantidad);
  if (promedio < 20.0f || promedio > 350.0f || desviacion > 38.0f) return 0.0f;

  ok = true;
  return promedio;
}

float limitarGeneral(float valor, float minimo, float maximo);

bool bpmReconciliado = false;
float bpmPacienteFinal = 0;


// =====================================================
//        BPM UNICO DEL PACIENTE - FUSION DE SENSORES
// =====================================================
// Se conservan los BPM individuales para diagnostico interno, pero la
// interfaz principal, el triaje y el modelo de presion utilizan un unico
// valor. El lobulo tiene prioridad cuando su señal es estable; MAX30102
// aporta redundancia y valida o reemplaza la lectura cuando corresponde.
#define BPM_UNIFICADO_BUFFER_N 11
float bpmUnificadoBuffer[BPM_UNIFICADO_BUFFER_N];
int bpmUnificadoCount = 0;
int bpmUnificadoIndex = 0;
float bpmPacienteUnificado = 0.0f;
bool bpmPacienteUnificadoValido = false;
bool bpmPacienteUnificadoCongelado = false;
String fuenteBPMUnificado = "Esperando sensores";
unsigned long ultimoBPMUnificadoGuardado = 0;

// =====================================================
//   FIABILIDAD CONGELADA Y SELECCION FINAL DE UN SENSOR
// =====================================================
// Estos valores son independientes de los BPM internos originales. Se capturan
// al terminar cada subetapa para que retirar el dedo del MAX30102 no reduzca
// artificialmente su calidad antes de realizar la comparacion final.
float fiabilidadBPMMAXCongelada = 0.0f;
float fiabilidadBPMPulsoCongelada = 0.0f;
bool fiabilidadBPMMAXDisponible = false;
bool fiabilidadBPMPulsoDisponible = false;
float bpmMAXParaComparacion = 0.0f;
float bpmPulsoParaComparacion = 0.0f;
bool bpmMAXParaComparacionValido = false;
bool bpmPulsoParaComparacionValido = false;
String detalleComparacionBPM = "Comparacion de fiabilidad pendiente";

float limitarFiabilidadBPM(float valor) {
  if (!isfinite(valor) || valor < 0.0f) return 0.0f;
  if (valor > 100.0f) return 100.0f;
  return valor;
}

float desviacionFiabilidadBPM(const float datos[], int cantidad) {
  if (cantidad < 2) return 999.0f;

  float media = 0.0f;
  int validos = 0;
  for (int i = 0; i < cantidad; i++) {
    if (!isfinite(datos[i])) continue;
    if (datos[i] < BPM_SENSOR_MIN || datos[i] > BPM_SENSOR_MAX) continue;
    media += datos[i];
    validos++;
  }
  if (validos < 2) return 999.0f;
  media /= (float)validos;

  float sumaCuadrados = 0.0f;
  for (int i = 0; i < cantidad; i++) {
    if (!isfinite(datos[i])) continue;
    if (datos[i] < BPM_SENSOR_MIN || datos[i] > BPM_SENSOR_MAX) continue;
    float diferencia = datos[i] - media;
    sumaCuadrados += diferencia * diferencia;
  }
  return sqrtf(sumaCuadrados / (float)validos);
}

float calcularFiabilidadBPMMAXFinal() {
  if (!max_bpmCongeladoValido ||
      max_bpmCongelado < BPM_SENSOR_MIN ||
      max_bpmCongelado > BPM_SENSOR_MAX) {
    return 0.0f;
  }

  float fiabilidad = 15.0f;

  // Cantidad de evidencia independiente generada por los detectores existentes.
  // Este bloque aporta como maximo 25 puntos, igual que en el sensor del lobulo.
  float aporteMuestras =
    (float)max_bpmCount * 1.45f +
    (float)max_totalBPMInterno * 1.55f +
    (float)max_totalHR * 0.90f +
    (float)max_bpmFallbackCount * 0.50f;
  if (aporteMuestras > 25.0f) aporteMuestras = 25.0f;
  fiabilidad += aporteMuestras;

  // Calidad optica congelada mientras el dedo aun se encuentra en el sensor.
  // La categoria completa aporta como maximo 20 puntos.
  if (max_calidadSenalOK()) {
    fiabilidad += 20.0f;
  } else {
    if (max_fingerPresent) fiabilidad += 5.0f;
    if (!max_sensorSaturado) fiabilidad += 3.0f;
    if (max_rawIR >= max_irMinQualityActual && max_rawIR <= max_irMaxQualityActual) fiabilidad += 6.0f;
    if (max_acLevel >= max_acMinQualityActual) fiabilidad += 6.0f;
  }

  // Dispersion de los BPM detectados directamente en la PPG del MAX30102.
  // La estabilidad aporta como maximo 20 puntos.
  if (max_bpmCount >= 2) {
    float dispersion = max_desviacionBPM();
    if (dispersion <= 3.5f) fiabilidad += 20.0f;
    else if (dispersion <= 6.0f) fiabilidad += 16.0f;
    else if (dispersion <= 9.0f) fiabilidad += 12.0f;
    else if (dispersion <= 13.0f) fiabilidad += 8.0f;
    else if (dispersion <= 18.0f) fiabilidad += 4.0f;
  }

  // Concordancia entre los metodos internos ya existentes del MAX30102.
  float estimadores[4];
  int totalEstimadores = 0;
  if (max_totalBPMInterno >= 3) {
    estimadores[totalEstimadores++] = max_promedioFiltrado(
      max_resultadosBPMInterno, max_totalBPMInterno, 8.0f
    );
  }
  if (max_totalHR >= 1) {
    estimadores[totalEstimadores++] = max_promedioFiltrado(
      max_resultadosHR, max_totalHR, 10.0f
    );
  }
  if (max_bpmFallbackCount >= 2) {
    estimadores[totalEstimadores++] = max_promedioFallbackBPM();
  }
  if (max_lastGoodBPM >= BPM_SENSOR_MIN && max_lastGoodBPM <= BPM_SENSOR_MAX) {
    estimadores[totalEstimadores++] = max_lastGoodBPM;
  }

  float sumaDiferencias = 0.0f;
  int estimadoresValidos = 0;
  for (int i = 0; i < totalEstimadores; i++) {
    if (estimadores[i] < BPM_SENSOR_MIN || estimadores[i] > BPM_SENSOR_MAX) continue;
    sumaDiferencias += fabsf(estimadores[i] - max_bpmCongelado);
    estimadoresValidos++;
  }
  if (estimadoresValidos >= 2) {
    float diferenciaMedia = sumaDiferencias / (float)estimadoresValidos;
    if (diferenciaMedia <= 3.0f) fiabilidad += 15.0f;
    else if (diferenciaMedia <= 6.0f) fiabilidad += 12.0f;
    else if (diferenciaMedia <= 10.0f) fiabilidad += 8.0f;
    else if (diferenciaMedia <= 16.0f) fiabilidad += 4.0f;
  } else if (estimadoresValidos == 1) {
    float diferenciaUnica = sumaDiferencias;
    if (diferenciaUnica <= 6.0f) fiabilidad += 6.0f;
    else if (diferenciaUnica <= 12.0f) fiabilidad += 3.0f;
  }

  unsigned long duracion = 0;
  if (max_fingerDetectedTime > 0 && max_tiempoCongelado >= max_fingerDetectedTime) {
    duracion = max_tiempoCongelado - max_fingerDetectedTime;
  }
  if (duracion >= 18000UL) fiabilidad += 5.0f;
  else if (duracion >= 12000UL) fiabilidad += 3.0f;

  return limitarFiabilidadBPM(fiabilidad);
}

float calcularFiabilidadBPMPulsoFinal() {
  if (!pulse_lecturaConfiable ||
      pulse_bpmCongelado < BPM_SENSOR_MIN ||
      pulse_bpmCongelado > BPM_SENSOR_MAX) {
    return 0.0f;
  }

  float fiabilidad = 15.0f;

  // La evidencia disponible aporta como maximo 25 puntos.
  float aporteMuestras =
    (float)pulse_bpmReliableCount * 0.85f +
    (float)pulse_ibiRobustCount * 1.00f +
    (float)pulse_stableIBICount * 0.65f +
    (float)pulse_bpmCount * 0.50f;
  if (aporteMuestras > 25.0f) aporteMuestras = 25.0f;
  fiabilidad += aporteMuestras;

  // La amplitud debe ser humana, pero no tan grande como un artefacto de movimiento.
  // La categoria de calidad de senal aporta como maximo 20 puntos.
  if (pulse_acCongelado >= PULSE_HUMAN_AC_MIN &&
      pulse_acCongelado < PULSE_MAX_MOTION_AC) {
    fiabilidad += 15.0f;
  } else if (pulse_acCongelado >= PULSE_SENSOR_AC_MIN &&
             pulse_acCongelado < PULSE_MAX_MOTION_AC) {
    fiabilidad += 7.0f;
  }
  if (pulse_dedoHumanoConfirmado) fiabilidad += 5.0f;

  // Estabilidad de las muestras que realmente llegaron al congelamiento final.
  // Esta categoria aporta como maximo 20 puntos.
  if (pulse_bpmReliableCount >= 2) {
    float dispersion = desviacionFiabilidadBPM(
      pulse_bpmReliableBuffer, pulse_bpmReliableCount
    );
    if (dispersion <= 3.0f) fiabilidad += 20.0f;
    else if (dispersion <= 5.5f) fiabilidad += 16.0f;
    else if (dispersion <= 8.0f) fiabilidad += 12.0f;
    else if (dispersion <= 12.0f) fiabilidad += 8.0f;
    else if (dispersion <= 17.0f) fiabilidad += 4.0f;
  } else if (pulse_bpmCount >= 2) {
    float dispersion = desviacionFiabilidadBPM(pulse_bpmBuffer, pulse_bpmCount);
    if (dispersion <= 6.0f) fiabilidad += 10.0f;
    else if (dispersion <= 12.0f) fiabilidad += 5.0f;
  }

  // Concordancia con estimadores independientes del mismo sensor.
  // Esta categoria aporta como maximo 15 puntos, igual que en el MAX30102.
  float estimadoresPulso[3];
  int totalEstimadoresPulso = 0;
  if (pulse_bpmMejoradoValido &&
      pulse_bpmMejorado >= BPM_SENSOR_MIN &&
      pulse_bpmMejorado <= BPM_SENSOR_MAX) {
    estimadoresPulso[totalEstimadoresPulso++] = pulse_bpmMejorado;
  }
  if (pulse_bpmAutocorrelacionValido &&
      pulse_bpmAutocorrelacion >= BPM_SENSOR_MIN &&
      pulse_bpmAutocorrelacion <= BPM_SENSOR_MAX) {
    estimadoresPulso[totalEstimadoresPulso++] = pulse_bpmAutocorrelacion;
  }
  bool ibiFinalOK = false;
  float dispersionIBIFinal = 999.0f;
  float bpmIBIFinal = pulse_calcularBPMDesdeIBIRobusto(
    ibiFinalOK, dispersionIBIFinal
  );
  if (ibiFinalOK && bpmIBIFinal >= BPM_SENSOR_MIN && bpmIBIFinal <= BPM_SENSOR_MAX) {
    estimadoresPulso[totalEstimadoresPulso++] = bpmIBIFinal;
  }

  float sumaDiferenciasPulso = 0.0f;
  int estimadoresPulsoValidos = 0;
  for (int i = 0; i < totalEstimadoresPulso; i++) {
    sumaDiferenciasPulso += fabsf(
      estimadoresPulso[i] - pulse_bpmCongelado
    );
    estimadoresPulsoValidos++;
  }
  if (estimadoresPulsoValidos >= 2) {
    float diferenciaMediaPulso =
      sumaDiferenciasPulso / (float)estimadoresPulsoValidos;
    if (diferenciaMediaPulso <= 3.0f) fiabilidad += 15.0f;
    else if (diferenciaMediaPulso <= 6.0f) fiabilidad += 12.0f;
    else if (diferenciaMediaPulso <= 10.0f) fiabilidad += 8.0f;
    else if (diferenciaMediaPulso <= 16.0f) fiabilidad += 4.0f;
  } else if (estimadoresPulsoValidos == 1) {
    float diferenciaUnicaPulso = sumaDiferenciasPulso;
    if (diferenciaUnicaPulso <= 6.0f) fiabilidad += 6.0f;
    else if (diferenciaUnicaPulso <= 12.0f) fiabilidad += 3.0f;
  }

  unsigned long duracion = 0;
  if (pulse_sensorDetectedTime > 0 && millis() >= pulse_sensorDetectedTime) {
    duracion = millis() - pulse_sensorDetectedTime;
  }
  if (duracion >= 18000UL) fiabilidad += 5.0f;
  else if (duracion >= 12000UL) fiabilidad += 3.0f;

  return limitarFiabilidadBPM(fiabilidad);
}

void congelarFiabilidadBPMMAX() {
  bpmMAXParaComparacion = max_bpmCongelado;
  bpmMAXParaComparacionValido =
    max_bpmCongeladoValido &&
    bpmMAXParaComparacion >= BPM_SENSOR_MIN &&
    bpmMAXParaComparacion <= BPM_SENSOR_MAX;

  fiabilidadBPMMAXCongelada = calcularFiabilidadBPMMAXFinal();
  fiabilidadBPMMAXDisponible = bpmMAXParaComparacionValido;

  Serial.print("Fiabilidad BPM MAX30102 congelada: ");
  Serial.print(fiabilidadBPMMAXCongelada, 1);
  Serial.println(" %");
}

void congelarFiabilidadBPMPulso() {
  bpmPulsoParaComparacion = pulse_bpmCongelado;
  bpmPulsoParaComparacionValido =
    pulse_lecturaConfiable &&
    bpmPulsoParaComparacion >= BPM_SENSOR_MIN &&
    bpmPulsoParaComparacion <= BPM_SENSOR_MAX;

  fiabilidadBPMPulsoCongelada = calcularFiabilidadBPMPulsoFinal();
  if (pulse_fiabilidadBPMSeleccionada > 0.0f) {
    fiabilidadBPMPulsoCongelada = pulse_fiabilidadBPMSeleccionada;
  }
  fiabilidadBPMPulsoDisponible = bpmPulsoParaComparacionValido;

  Serial.print("Fiabilidad BPM sensor del lobulo congelada: ");
  Serial.print(fiabilidadBPMPulsoCongelada, 1);
  Serial.println(" %");
}

bool seleccionarBPMFinalPorFiabilidad() {
  if (!max_medicionCongelada || !pulse_lecturaCongelada) return false;

  float maximo = max_bpmCongelado;
  float pulso = pulse_bpmCongelado;

  bool mAutoOK = false;
  float mAutoCorr = 0.0f;
  float mAuto = max_calcularBPMAutocorrelacionExtendida(mAutoOK, mAutoCorr);

  bool pAutoOK = false;
  float pAuto = pulse_calcularBPMAutocorrelacion(pAutoOK);

  bool pIbiOK = false;
  float pIbiDisp = 999.0f;
  float pIbi = pulse_calcularBPMDesdeIBIRobusto(pIbiOK, pIbiDisp);
  float pIbiCv = 999.0f;
  if (pIbiOK && pIbi > 0.0f) {
    float ibiRef = 60000.0f / pIbi;
    if (ibiRef > 0.0f) pIbiCv = pIbiDisp / ibiRef;
  }

  float pDoble = 0.0f;
  float pDobleQ = 0.0f;
  bool pDobleOK = pulse_detectarDoblePicoAlternante(pDoble, pDobleQ);

  // Corrige solo un armonico MUY claro del MAX y solo si la autocorrelacion
  // tiene calidad alta. No se modifica el valor congelado original.
  bool maxArmonicoCorregido = false;
  if (max_bpmCongeladoValido && mAutoOK && mAutoCorr >= 0.45f &&
      mAuto >= BPM_SENSOR_MIN && mAuto <= BPM_SENSOR_MAX) {
    float relacion = maximo / mAuto;
    if ((relacion >= 1.80f && relacion <= 2.20f) ||
        (relacion >= 2.75f && relacion <= 3.25f)) {
      maximo = mAuto;
      maxArmonicoCorregido = true;
    }
  }

  // Evidencia interna del MAX30102.
  int apoyosMax = 0;
  float tolMax = max(8.0f, maximo * 0.10f);
  if (mAutoOK && mAutoCorr >= 0.38f && fabsf(mAuto - maximo) <= tolMax) apoyosMax++;
  if (max_totalHR >= 3) {
    float hrAlg = max_promedioFiltrado(max_resultadosHR, max_totalHR, 10.0f);
    if (hrAlg >= BPM_SENSOR_MIN && hrAlg <= BPM_SENSOR_MAX && fabsf(hrAlg - maximo) <= tolMax) apoyosMax++;
  }
  if (max_bpmFallbackCount >= 4) {
    float hrFallback = max_promedioFallbackBPM();
    if (hrFallback >= BPM_SENSOR_MIN && hrFallback <= BPM_SENSOR_MAX && fabsf(hrFallback - maximo) <= tolMax) apoyosMax++;
  }
  if (max_bpmCount >= 5 && max_desviacionBPM() <= 10.0f) apoyosMax++;

  // Evidencia interna del lobulo.
  int apoyosPulso = 0;
  float tolPulso = max(8.0f, pulso * 0.10f);
  if (pAutoOK && pulse_autocorrCalidad >= 0.36f && fabsf(pAuto - pulso) <= tolPulso) apoyosPulso++;
  if (pIbiOK && pIbiCv <= BPM_IBI_CV_MAX && fabsf(pIbi - pulso) <= tolPulso) apoyosPulso++;
  if (pulse_bpmMejoradoValido && fabsf(pulse_bpmMejorado - pulso) <= tolPulso) apoyosPulso++;
  if (pDobleOK && pDobleQ >= 0.45f && fabsf(pDoble - pulso) <= tolPulso) apoyosPulso++;

  bool maxOK =
    max_bpmCongeladoValido &&
    maximo >= BPM_SENSOR_MIN && maximo <= BPM_SENSOR_MAX &&
    max_bpmAltoConfirmado10(maximo) &&
    fiabilidadBPMMAXCongelada >= BPM_FIABILIDAD_MIN_SENSOR &&
    apoyosMax >= 2;

  bool pulsoOK =
    pulse_lecturaConfiable &&
    pulso >= BPM_SENSOR_MIN && pulso <= BPM_SENSOR_MAX &&
    pulse_bpmAltoConfirmado(pulso) &&
    fiabilidadBPMPulsoCongelada >= BPM_FIABILIDAD_MIN_SENSOR &&
    apoyosPulso >= 2;

  // RESPALDO FINAL: el rechazo de picos evita que artefactos entren al calculo,
  // pero no deja la pantalla sin BPM cuando existe al menos una estimacion fisica
  // util. Se busca el grupo de candidatos con mayor consenso; si no hay grupo,
  // se conserva el candidato individual de mayor calidad. Nunca se inventa un
  // valor fijo: todos los candidatos provienen de las senales realmente medidas.
  auto finalizarConMejorBPMDisponible = [&](const String &motivo) {
    float candidatos[10];
    float pesos[10];
    uint8_t fuenteCandidato[10]; // 1 = MAX30102, 2 = sensor de pulso del lobulo
    int n = 0;

    // IMPORTANTE: la regla de 10 picos pertenece SOLO a los candidatos derivados
    // del sensor de pulso del lobulo cuando superan 120 BPM. Los valores <=120
    // no se modifican ni se dividen entre 2/3. El MAX30102 mantiene su propia
    // validacion independiente y puede actuar como respaldo al finalizar.
    auto agregarMAX = [&](float valor, float peso) {
      if (!isfinite(valor) || valor < BPM_SENSOR_MIN || valor > BPM_SENSOR_MAX) return;

      // Esta era la salida por la que podia colarse un 130-180 BPM de respaldo.
      // Ahora >120 solo entra si el MAX30102 sostuvo 10 picos consecutivos.
      if (valor > PULSE_BPM_UMBRAL_CONFIRMACION_ALTA &&
          !max_bpmAltoConfirmado10(valor)) return;

      if (n >= 10) return;
      candidatos[n] = valor;
      pesos[n] = max(0.10f, peso);
      fuenteCandidato[n] = 1;
      n++;
    };

    auto agregarPulso = [&](float valor, float peso) {
      if (!isfinite(valor) || valor < BPM_SENSOR_MIN || valor > BPM_SENSOR_MAX) return;
      if (valor > PULSE_BPM_UMBRAL_CONFIRMACION_ALTA &&
          !pulse_tieneMinimoPicosConsecutivos()) return;
      if (n >= 10) return;
      candidatos[n] = valor;
      pesos[n] = max(0.10f, peso);
      fuenteCandidato[n] = 2;
      n++;
    };

    // Estimadores robustos del MAX30102: no dependen del contador de picos del lobulo.
    if (max_bpmCongeladoValido) agregarMAX(maximo, 0.55f + fiabilidadBPMMAXCongelada / 100.0f);
    if (mAutoOK && mAutoCorr >= 0.22f) agregarMAX(mAuto, 0.55f + mAutoCorr);
    if (max_totalHR >= 1) {
      float hrAlg = max_promedioFiltrado(max_resultadosHR, max_totalHR, 14.0f);
      agregarMAX(hrAlg, 0.55f + min(0.45f, max_totalHR * 0.08f));
    }
    if (max_bpmFallbackCount >= 2) {
      agregarMAX(max_promedioFallbackBPM(), 0.65f + min(0.35f, max_bpmFallbackCount * 0.04f));
    }
    if (max_lastGoodBPM >= BPM_SENSOR_MIN && max_lastGoodBPM <= BPM_SENSOR_MAX)
      agregarMAX(max_lastGoodBPM, 0.50f);

    // Estimadores del lobulo: <=120 entran exactamente como antes; >120 solo
    // entran si la taquicardia fue confirmada por 10 picos consecutivos.
    if (pulse_lecturaConfiable) agregarPulso(pulso, 0.55f + fiabilidadBPMPulsoCongelada / 100.0f);
    if (pAutoOK && pulse_autocorrCalidad >= 0.22f) agregarPulso(pAuto, 0.60f + pulse_autocorrCalidad);
    if (pIbiOK) {
      float qIbi = (pIbiCv < 1.0f) ? max(0.15f, 1.0f - pIbiCv / 0.25f) : 0.15f;
      agregarPulso(pIbi, 0.70f + qIbi);
    }
    if (pDobleOK && pDobleQ >= 0.25f) agregarPulso(pDoble, 0.55f + pDobleQ);
    if (pulse_bpmMejoradoValido) agregarPulso(pulse_bpmMejorado, 0.55f);

    if (n <= 0) {
      // Respaldo de ultimo nivel SOLO cuando no hubo ningun estimador robusto.
      // No se mezcla con el consenso normal para evitar desplazar BPM <=120.
      // Primero se intenta el MAX30102, porque su validacion es independiente.
      float ultimoMedido = 0.0f;
      uint8_t fuenteUltimoMedido = 0; // 1 = MAX30102, 2 = lobulo

      float maxUltimos[5] = {
        max_bpmCongelado,
        max_bpmFinal,
        max_bpm,
        max_bpmFallback,
        max_lastGoodBPM
      };
      for (int i = 0; i < 5; i++) {
        float v = maxUltimos[i];
        if (!isfinite(v) || v < BPM_SENSOR_MIN || v > BPM_SENSOR_MAX) continue;
        if (v > PULSE_BPM_UMBRAL_CONFIRMACION_ALTA &&
            !max_bpmAltoConfirmado10(v)) continue;
        ultimoMedido = v;
        fuenteUltimoMedido = 1;
        break;
      }

      // Si los valores finales del MAX eran altos pero no llegaron a 10
      // confirmaciones, recuperar una medicion REAL previa <=120 antes de
      // declarar que no existe BPM.
      if (ultimoMedido <= 0.0f) {
        for (int i = max_totalBPMInterno - 1; i >= 0; i--) {
          float v = max_resultadosBPMInterno[i];
          if (isfinite(v) && v >= BPM_SENSOR_MIN &&
              v <= PULSE_BPM_UMBRAL_CONFIRMACION_ALTA) {
            ultimoMedido = v;
            fuenteUltimoMedido = 1;
            break;
          }
        }
      }

      if (ultimoMedido <= 0.0f) {
        for (int i = max_totalHR - 1; i >= 0; i--) {
          float v = max_resultadosHR[i];
          if (isfinite(v) && v >= BPM_SENSOR_MIN &&
              v <= PULSE_BPM_UMBRAL_CONFIRMACION_ALTA) {
            ultimoMedido = v;
            fuenteUltimoMedido = 1;
            break;
          }
        }
      }

      if (ultimoMedido <= 0.0f && max_bpmCount > 0) {
        for (int k = 0; k < max_bpmCount; k++) {
          int idx = max_bpmIndex - 1 - k;
          while (idx < 0) idx += MAX_BPM_AVG_N;
          float v = max_bpmBuffer[idx];
          if (isfinite(v) && v >= BPM_SENSOR_MIN &&
              v <= PULSE_BPM_UMBRAL_CONFIRMACION_ALTA) {
            ultimoMedido = v;
            fuenteUltimoMedido = 1;
            break;
          }
        }
      }

      // Si el MAX no dejo numero, se usa el ultimo BPM REAL del lobulo <=120.
      if (ultimoMedido <= 0.0f && pulse_bpmCount > 0) {
        for (int k = 0; k < pulse_bpmCount; k++) {
          int idx = pulse_bpmIndex - 1 - k;
          while (idx < 0) idx += PULSE_BPM_AVG_N;
          float v = pulse_bpmBuffer[idx];
          if (isfinite(v) && v >= BPM_SENSOR_MIN &&
              v <= PULSE_BPM_UMBRAL_CONFIRMACION_ALTA) {
            ultimoMedido = v;
            fuenteUltimoMedido = 2;
            break;
          }
        }
      }

      if (ultimoMedido <= 0.0f) {
        float pulsoUltimos[3] = { pulse_bpm, pulse_bpmMejorado, 0.0f };
        if (pulse_lastGoodIBI >= IBI_SENSOR_MIN_MS &&
            pulse_lastGoodIBI <= IBI_SENSOR_MAX_MS) {
          pulsoUltimos[2] = 60000.0f / (float)pulse_lastGoodIBI;
        }
        for (int i = 0; i < 3; i++) {
          float v = pulsoUltimos[i];
          if (!isfinite(v) || v < BPM_SENSOR_MIN || v > BPM_SENSOR_MAX) continue;
          if (v > PULSE_BPM_UMBRAL_CONFIRMACION_ALTA &&
              !pulse_tieneMinimoPicosConsecutivos()) continue;
          ultimoMedido = v;
          fuenteUltimoMedido = 2;
          break;
        }
      }

      if (ultimoMedido > 0.0f) {
        bpmPacienteUnificado = roundf(ultimoMedido);
        bpmPacienteUnificadoValido = true;
        bpmPacienteUnificadoCongelado = true;
        bpmPacienteFinal = bpmPacienteUnificado;
        detalleComparacionBPM = motivo + " | respaldo final sin alterar BPM normales";
        if (fuenteUltimoMedido == 1) fuenteBPMUnificado = "MAX30102";
        else if (fuenteUltimoMedido == 2) fuenteBPMUnificado = "Sensor de pulso del lobulo";
        else fuenteBPMUnificado = "Sensores cardiovasculares";
        return;
      }

      bpmPacienteUnificado = 0.0f;
      bpmPacienteUnificadoValido = false;
      bpmPacienteUnificadoCongelado = true;
      bpmPacienteFinal = 0.0f;
      detalleComparacionBPM = motivo + " | sensores sin candidato numerico real";
      fuenteBPMUnificado = "Esperando sensores";
      return;
    }

    int mejorCoincidencia = 0;
    float mejorPeso = -1.0f;
    float mejorCentro = candidatos[0];

    for (int i = 0; i < n; i++) {
      float tolerancia = max(9.0f, candidatos[i] * 0.11f);
      int coincidencias = 0;
      float pesoGrupo = 0.0f;
      for (int j = 0; j < n; j++) {
        if (fabsf(candidatos[j] - candidatos[i]) <= tolerancia) {
          coincidencias++;
          pesoGrupo += pesos[j];
        }
      }
      if (coincidencias > mejorCoincidencia ||
          (coincidencias == mejorCoincidencia && pesoGrupo > mejorPeso)) {
        mejorCoincidencia = coincidencias;
        mejorPeso = pesoGrupo;
        mejorCentro = candidatos[i];
      }
    }

    float elegido = mejorCentro;
    if (mejorCoincidencia >= 2) {
      float tolerancia = max(9.0f, mejorCentro * 0.11f);
      double suma = 0.0;
      double sumaPesos = 0.0;
      for (int i = 0; i < n; i++) {
        if (fabsf(candidatos[i] - mejorCentro) <= tolerancia) {
          suma += (double)candidatos[i] * (double)pesos[i];
          sumaPesos += (double)pesos[i];
        }
      }
      if (sumaPesos > 0.0) elegido = (float)(suma / sumaPesos);
    } else {
      int mejor = 0;
      for (int i = 1; i < n; i++) {
        if (pesos[i] > pesos[mejor]) mejor = i;
      }
      elegido = candidatos[mejor];
    }

    bpmPacienteUnificado = roundf(elegido);
    bpmPacienteUnificadoValido =
      bpmPacienteUnificado >= BPM_SENSOR_MIN && bpmPacienteUnificado <= BPM_SENSOR_MAX;
    bpmPacienteUnificadoCongelado = true;
    bpmPacienteFinal = bpmPacienteUnificadoValido ? bpmPacienteUnificado : 0.0f;
    detalleComparacionBPM = motivo + " | respaldo robusto sin correccion artificial 2x/3x";

    bool usadoMAXInterfaz = false;
    bool usadoPulsoInterfaz = false;
    float tolFuenteInterfaz = max(9.0f, elegido * 0.11f);
    for (int i = 0; i < n; i++) {
      if (fabsf(candidatos[i] - elegido) <= tolFuenteInterfaz) {
        if (fuenteCandidato[i] == 1) usadoMAXInterfaz = true;
        if (fuenteCandidato[i] == 2) usadoPulsoInterfaz = true;
      }
    }
    if (usadoMAXInterfaz && usadoPulsoInterfaz)
      fuenteBPMUnificado = "MAX30102 + sensor de pulso del lobulo";
    else if (usadoMAXInterfaz)
      fuenteBPMUnificado = "MAX30102";
    else if (usadoPulsoInterfaz)
      fuenteBPMUnificado = "Sensor de pulso del lobulo";
    else
      fuenteBPMUnificado = "Sensores cardiovasculares";

    Serial.print("BPM final por respaldo robusto: ");
    Serial.print(bpmPacienteUnificado, 0);
    Serial.print(" BPM | candidatos: ");
    Serial.print(n);
    Serial.print(" | coincidencias: ");
    Serial.println(mejorCoincidencia);
  };

  if (!maxOK && !pulsoOK) {
    finalizarConMejorBPMDisponible("Evidencia estricta insuficiente");
    return true;
  }

  // Un solo sensor puede publicar BPM solamente con fiabilidad alta.
  if (maxOK && !pulsoOK) {
    if (fiabilidadBPMMAXCongelada < BPM_FIABILIDAD_MIN_SENSOR_UNICO) {
      finalizarConMejorBPMDisponible("MAX30102 con fiabilidad estricta insuficiente");
      return true;
    }
    bpmPacienteUnificado = roundf(maximo);
    bpmPacienteUnificadoValido = true;
    bpmPacienteUnificadoCongelado = true;
    bpmPacienteFinal = bpmPacienteUnificado;
    detalleComparacionBPM = maxArmonicoCorregido ?
      "MAX30102 corregido por autocorrelacion y validado" :
      "MAX30102 validado por consenso interno";
    fuenteBPMUnificado = "MAX30102";
    return true;
  }

  if (!maxOK && pulsoOK) {
    if (fiabilidadBPMPulsoCongelada < BPM_FIABILIDAD_MIN_SENSOR_UNICO) {
      finalizarConMejorBPMDisponible("Lobulo con fiabilidad estricta insuficiente");
      return true;
    }
    bpmPacienteUnificado = roundf(pulso);
    bpmPacienteUnificadoValido = true;
    bpmPacienteUnificadoCongelado = true;
    bpmPacienteFinal = bpmPacienteUnificado;
    detalleComparacionBPM = "Lobulo validado por consenso interno";
    fuenteBPMUnificado = "Sensor de pulso del lobulo";
    return true;
  }

  float diferencia = fabsf(maximo - pulso);
  float toleranciaConcordancia = max(BPM_CONCORDANCIA_ABS,
                                     min(maximo, pulso) * BPM_CONCORDANCIA_REL);
  float finalBPM = 0.0f;
  String fuenteFinalInterfaz = "Sensores cardiovasculares";

  if (diferencia <= toleranciaConcordancia) {
    float qMax = max(0.25f, fiabilidadBPMMAXCongelada / 100.0f);
    float qPul = max(0.25f, fiabilidadBPMPulsoCongelada / 100.0f);
    finalBPM = (maximo * qMax + pulso * qPul) / (qMax + qPul);
    detalleComparacionBPM = "MAX30102 y lobulo concordantes";
    fuenteFinalInterfaz = "MAX30102 + sensor de pulso del lobulo";
  } else {
    // Cuando dos sensores con buena evidencia discrepan mucho, NO se inventa
    // un promedio ni se elige el menor por defecto. Solo se conserva uno si
    // su fiabilidad es claramente superior y su consenso interno es fuerte.
    bool maxFuerte = fiabilidadBPMMAXCongelada >= BPM_FIABILIDAD_ALTA && apoyosMax >= 3;
    bool pulsoFuerte = fiabilidadBPMPulsoCongelada >= BPM_FIABILIDAD_ALTA && apoyosPulso >= 3;
    float diferenciaFiabilidad = fiabilidadBPMMAXCongelada - fiabilidadBPMPulsoCongelada;

    if (maxFuerte && !pulsoFuerte &&
        diferenciaFiabilidad >= BPM_MARGEN_FIABILIDAD_SELECCION) {
      finalBPM = maximo;
      detalleComparacionBPM = "MAX30102 seleccionado: evidencia claramente superior";
      fuenteFinalInterfaz = "MAX30102";
    } else if (pulsoFuerte && !maxFuerte &&
               -diferenciaFiabilidad >= BPM_MARGEN_FIABILIDAD_SELECCION) {
      finalBPM = pulso;
      detalleComparacionBPM = "Lobulo seleccionado: evidencia claramente superior";
      fuenteFinalInterfaz = "Sensor de pulso del lobulo";
    } else {
      finalizarConMejorBPMDisponible("Discordancia MAX30102/lobulo");
      Serial.print("Discordancia BPM | MAX="); Serial.print(maximo, 1);
      Serial.print(" | Lobulo="); Serial.print(pulso, 1);
      Serial.print(" | qMAX="); Serial.print(fiabilidadBPMMAXCongelada, 1);
      Serial.print(" | qLobulo="); Serial.println(fiabilidadBPMPulsoCongelada, 1);
      return true;
    }
  }

  // Cinturon final: nunca publicar >120 sin 10 eventos altos consecutivos
  // confirmados por el lobulo o por el detector interno del MAX30102.
  if (!bpmAltoGlobalConfirmado10(finalBPM)) {
    finalizarConMejorBPMDisponible("BPM >120 sin 10 picos altos consecutivos");
    return true;
  }

  bpmPacienteUnificado = roundf(finalBPM);
  bpmPacienteUnificadoValido =
    bpmPacienteUnificado >= BPM_SENSOR_MIN && bpmPacienteUnificado <= BPM_SENSOR_MAX;
  bpmPacienteUnificadoCongelado = true;
  bpmPacienteFinal = bpmPacienteUnificado;
  fuenteBPMUnificado = fuenteFinalInterfaz;

  Serial.println();
  Serial.println("========== CONSENSO FINAL BPM ESTRICTO ==========");
  Serial.print("MAX30102 usado: "); Serial.print(maximo, 1);
  Serial.print(" | q="); Serial.print(fiabilidadBPMMAXCongelada, 1);
  Serial.print(" | apoyos="); Serial.println(apoyosMax);
  Serial.print("Lobulo usado: "); Serial.print(pulso, 1);
  Serial.print(" | q="); Serial.print(fiabilidadBPMPulsoCongelada, 1);
  Serial.print(" | apoyos="); Serial.println(apoyosPulso);
  Serial.print("Resultado: "); Serial.println(bpmPacienteUnificado, 0);
  Serial.println("==================================================");
  return true;
}

float ordenarYMedianaBPMUnificado(float datos[], int cantidad) {
  if (cantidad <= 0) return 0.0f;
  for (int i = 0; i < cantidad - 1; i++) {
    for (int j = i + 1; j < cantidad; j++) {
      if (datos[j] < datos[i]) {
        float auxiliar = datos[i];
        datos[i] = datos[j];
        datos[j] = auxiliar;
      }
    }
  }
  if ((cantidad % 2) == 0) return 0.5f * (datos[cantidad / 2 - 1] + datos[cantidad / 2]);
  return datos[cantidad / 2];
}

float calidadBPMOreja() {
  bool valido = pulse_lecturaConfiable || pulse_bpmMejoradoValido || pulse_bpmValido;
  float valor = pulse_lecturaConfiable ? pulse_bpmCongelado : (pulse_bpmMejoradoValido ? pulse_bpmMejorado : pulse_bpm);
  if (!valido || valor < BPM_SENSOR_MIN || valor > BPM_SENSOR_MAX) return 0.0f;

  float calidad = 0.35f;
  calidad += min(0.25f, pulse_bpmCount * 0.025f);
  calidad += min(0.20f, pulse_bpmReliableCount * 0.015f);
  calidad += min(0.15f, pulse_stableIBICount * 0.015f);
  if (pulse_acLevel >= PULSE_HUMAN_AC_MIN && pulse_acLevel < PULSE_MAX_MOTION_AC) calidad += 0.10f;
  if (pulse_lecturaConfiable) calidad += 0.10f;
  if (calidad > 1.0f) calidad = 1.0f;
  return calidad;
}

float calidadBPMMAX30102() {
  bool valido = max_bpmCongeladoValido || max_bpmListo || max_bpmValido;
  float valor = max_bpmCongeladoValido ? max_bpmCongelado : (max_bpmListo ? max_bpmFinal : max_bpm);
  if (!valido || valor < BPM_SENSOR_MIN || valor > BPM_SENSOR_MAX) return 0.0f;

  float calidad = 0.35f;
  calidad += min(0.25f, max_bpmCount * 0.025f);
  calidad += min(0.20f, max_totalBPMInterno * 0.025f);
  if (max_calidadSenalOK()) calidad += 0.20f;
  if (max_bpmCongeladoValido) calidad += 0.10f;
  if (calidad > 1.0f) calidad = 1.0f;
  return calidad;
}

void reiniciarBPMUnificado() {
  bpmUnificadoCount = 0;
  bpmUnificadoIndex = 0;
  bpmPacienteUnificado = 0.0f;
  bpmPacienteUnificadoValido = false;
  bpmPacienteUnificadoCongelado = false;
  fuenteBPMUnificado = "Esperando sensores";
  ultimoBPMUnificadoGuardado = 0;
  fiabilidadBPMMAXCongelada = 0.0f;
  fiabilidadBPMPulsoCongelada = 0.0f;
  fiabilidadBPMMAXDisponible = false;
  fiabilidadBPMPulsoDisponible = false;
  bpmMAXParaComparacion = 0.0f;
  bpmPulsoParaComparacion = 0.0f;
  bpmMAXParaComparacionValido = false;
  bpmPulsoParaComparacionValido = false;
  detalleComparacionBPM = "Comparacion de fiabilidad pendiente";
  for (int i = 0; i < BPM_UNIFICADO_BUFFER_N; i++) bpmUnificadoBuffer[i] = 0.0f;
}

void actualizarBPMUnificado() {
  if (bpmPacienteUnificadoCongelado) return;

  // IMPORTANTE: el modo exclusivo del lobulo se evalua ANTES que cualquier
  // selector de respaldo. En la version anterior el selector se ejecutaba
  // primero y podia publicar un BPM aunque la evidencia estricta fuera
  // insuficiente. Ese era el origen del valor falso mostrado en la interfaz.
  if (PULSE_BPM_SIN_RESPALDO_MAX30102) {
    float bpmSoloLobulo = pulse_lecturaConfiable ? pulse_bpmCongelado : pulse_bpm;
    bool bpmSoloLobuloOK =
      (pulse_lecturaConfiable || pulse_bpmValido) &&
      bpmSoloLobulo >= BPM_SENSOR_MIN && bpmSoloLobulo <= BPM_SENSOR_MAX &&
      pulse_bpmAltoConfirmado(bpmSoloLobulo);

    // Mientras se mide, el BPM principal sigue siendo exclusivamente el lobulo.
    // Pero una vez que MAX30102 y lobulo ya terminaron, NO dejamos la pantalla
    // final en "--" si la validacion estricta del lobulo fallo. En ese instante
    // se activa el selector de respaldo, manteniendo la regla especial >120.
    if (!bpmSoloLobuloOK &&
        max_medicionCongelada &&
        pulse_lecturaCongelada) {
      if (seleccionarBPMFinalPorFiabilidad()) return;
    }

    if (!bpmSoloLobuloOK) {
      bpmPacienteUnificadoValido = false;
      fuenteBPMUnificado = "Sensor de pulso del lobulo";
      return;
    }

    bool lecturaLobuloFinal = pulse_lecturaCongelada && pulse_lecturaConfiable;
    if (lecturaLobuloFinal) {
      bpmPacienteUnificado = roundf(bpmSoloLobulo);
      bpmPacienteUnificadoValido = true;
      bpmPacienteUnificadoCongelado = true;
      bpmPacienteFinal = bpmPacienteUnificado;
      fuenteBPMUnificado = "Sensor de pulso del lobulo";

      Serial.print("BPM final exclusivo del sensor de pulso: " );
      Serial.print(bpmPacienteUnificado, 0);
      Serial.println(" BPM");
      return;
    }

    unsigned long ahoraLobulo = millis();
    if (ahoraLobulo - ultimoBPMUnificadoGuardado < 300UL) return;
    ultimoBPMUnificadoGuardado = ahoraLobulo;

    bpmUnificadoBuffer[bpmUnificadoIndex] = bpmSoloLobulo;
    bpmUnificadoIndex++;
    if (bpmUnificadoIndex >= BPM_UNIFICADO_BUFFER_N) bpmUnificadoIndex = 0;
    if (bpmUnificadoCount < BPM_UNIFICADO_BUFFER_N) bpmUnificadoCount++;

    float copiaSoloLobulo[BPM_UNIFICADO_BUFFER_N];
    for (int i = 0; i < bpmUnificadoCount; i++) {
      copiaSoloLobulo[i] = bpmUnificadoBuffer[i];
    }
    float medianaSoloLobulo = ordenarYMedianaBPMUnificado(
      copiaSoloLobulo, bpmUnificadoCount
    );

    float sumaSoloLobulo = 0.0f;
    int cantidadSoloLobulo = 0;
    for (int i = 0; i < bpmUnificadoCount; i++) {
      if (fabsf(bpmUnificadoBuffer[i] - medianaSoloLobulo) <= 10.0f) {
        sumaSoloLobulo += bpmUnificadoBuffer[i];
        cantidadSoloLobulo++;
      }
    }
    float robustoSoloLobulo = (cantidadSoloLobulo > 0) ?
      (sumaSoloLobulo / (float)cantidadSoloLobulo) : medianaSoloLobulo;

    if (!bpmPacienteUnificadoValido) bpmPacienteUnificado = robustoSoloLobulo;
    else bpmPacienteUnificado += 0.28f * (robustoSoloLobulo - bpmPacienteUnificado);

    bpmPacienteUnificadoValido =
      bpmPacienteUnificado >= BPM_SENSOR_MIN &&
      bpmPacienteUnificado <= BPM_SENSOR_MAX;
    fuenteBPMUnificado = "Sensor de pulso del lobulo";
    return;
  }

  // Solo se llega al selector multsensor si el modo exclusivo del lobulo fue
  // desactivado explicitamente.
  if (seleccionarBPMFinalPorFiabilidad()) return;

  float bpmOreja = pulse_lecturaConfiable ? pulse_bpmCongelado :
                   (pulse_bpmMejoradoValido ? pulse_bpmMejorado : pulse_bpm);
  float bpmMAX = max_bpmCongeladoValido ? max_bpmCongelado :
                 (max_bpmListo ? max_bpmFinal : max_bpm);

  float calidadOreja = calidadBPMOreja();
  float calidadMAX = calidadBPMMAX30102();
  bool orejaOK = calidadOreja > 0.0f && bpmOreja >= BPM_SENSOR_MIN && bpmOreja <= BPM_SENSOR_MAX;
  bool maxOK = calidadMAX > 0.0f && bpmMAX >= BPM_SENSOR_MIN && bpmMAX <= BPM_SENSOR_MAX;

  float candidato = 0.0f;
  String fuenteCandidata = "Esperando sensores";

  if (orejaOK && maxOK) {
    float diferencia = fabsf(bpmOreja - bpmMAX);
    if (diferencia <= 15.0f) {
      float pesoOreja = 0.60f + 0.25f * calidadOreja;
      float pesoMAX = 0.40f + 0.20f * calidadMAX;
      candidato = (bpmOreja * pesoOreja + bpmMAX * pesoMAX) / (pesoOreja + pesoMAX);
      fuenteCandidata = "MAX30102 + sensor de pulso del lobulo";
    } else if (calidadOreja >= calidadMAX + 0.10f) {
      candidato = bpmOreja;
      fuenteCandidata = "Sensor de pulso del lobulo";
    } else if (calidadMAX >= calidadOreja + 0.10f) {
      candidato = bpmMAX;
      fuenteCandidata = "MAX30102";
    } else if (bpmPacienteUnificadoValido) {
      candidato = (fabsf(bpmOreja - bpmPacienteUnificado) <= fabsf(bpmMAX - bpmPacienteUnificado)) ? bpmOreja : bpmMAX;
      fuenteCandidata = (candidato == bpmOreja) ? "Sensor de pulso del lobulo" : "MAX30102";
    } else {
      candidato = (calidadOreja >= calidadMAX) ? bpmOreja : bpmMAX;
      fuenteCandidata = (candidato == bpmOreja) ? "Sensor de pulso del lobulo" : "MAX30102";
    }
  } else if (orejaOK) {
    candidato = bpmOreja;
    fuenteCandidata = "Sensor de pulso del lobulo";
  } else if (maxOK) {
    candidato = bpmMAX;
    fuenteCandidata = "MAX30102";
  } else {
    return;
  }

  if (candidato < BPM_SENSOR_MIN || candidato > BPM_SENSOR_MAX) return;

  unsigned long ahora = millis();
  bool sensoresCongelados = max_medicionCongelada && pulse_lecturaCongelada;
  if (!sensoresCongelados && ahora - ultimoBPMUnificadoGuardado < 350UL) return;
  ultimoBPMUnificadoGuardado = ahora;

  if (bpmPacienteUnificadoValido) {
    float limiteSalto = max(18.0f, bpmPacienteUnificado * 0.20f);
    if (fabsf(candidato - bpmPacienteUnificado) > limiteSalto) {
      candidato = bpmPacienteUnificado + ((candidato > bpmPacienteUnificado) ? limiteSalto : -limiteSalto);
    }
  }

  bpmUnificadoBuffer[bpmUnificadoIndex] = candidato;
  bpmUnificadoIndex++;
  if (bpmUnificadoIndex >= BPM_UNIFICADO_BUFFER_N) bpmUnificadoIndex = 0;
  if (bpmUnificadoCount < BPM_UNIFICADO_BUFFER_N) bpmUnificadoCount++;

  float copia[BPM_UNIFICADO_BUFFER_N];
  for (int i = 0; i < bpmUnificadoCount; i++) copia[i] = bpmUnificadoBuffer[i];
  float mediana = ordenarYMedianaBPMUnificado(copia, bpmUnificadoCount);

  float suma = 0.0f;
  int cantidad = 0;
  for (int i = 0; i < bpmUnificadoCount; i++) {
    if (fabsf(bpmUnificadoBuffer[i] - mediana) <= 12.0f) {
      suma += bpmUnificadoBuffer[i];
      cantidad++;
    }
  }
  float robusto = (cantidad > 0) ? (suma / (float)cantidad) : mediana;

  if (!bpmPacienteUnificadoValido) bpmPacienteUnificado = robusto;
  else {
    float alpha = sensoresCongelados ? 0.55f : 0.20f;
    bpmPacienteUnificado += alpha * (robusto - bpmPacienteUnificado);
  }

  bpmPacienteUnificadoValido = (bpmPacienteUnificado >= BPM_SENSOR_MIN && bpmPacienteUnificado <= BPM_SENSOR_MAX);
  fuenteBPMUnificado = fuenteCandidata;

  if (sensoresCongelados && bpmPacienteUnificadoValido) {
    bpmPacienteUnificado = roundf(bpmPacienteUnificado);
    bpmPacienteUnificadoCongelado = true;
    bpmPacienteFinal = bpmPacienteUnificado;
    // La interfaz muestra unicamente el sensor de origen.

    Serial.print("BPM unico del paciente: ");
    Serial.print(bpmPacienteUnificado, 0);
    Serial.print(" BPM | Fuente: ");
    Serial.println(fuenteBPMUnificado);
  }
}

float obtenerBPMUnificado() {
  actualizarBPMUnificado();
  return bpmPacienteUnificado;
}

bool obtenerBPMUnificadoValido() {
  actualizarBPMUnificado();
  return bpmPacienteUnificadoValido;
}

String obtenerFuenteBPMUnificado() {
  actualizarBPMUnificado();

  // La interfaz solo informa de que sensor proviene el BPM.
  // Los detalles de filtros, correcciones, respaldo y consenso se conservan
  // internamente para diagnostico/Serial, pero no se muestran al paciente.
  String f = fuenteBPMUnificado;
  String fl = f;
  fl.toLowerCase();

  bool mencionaMAX = fl.indexOf("max30102") >= 0;
  bool mencionaLobulo = fl.indexOf("lobulo") >= 0;

  if (mencionaMAX && mencionaLobulo) return "MAX30102 + sensor de pulso del lobulo";
  if (mencionaMAX) return "MAX30102";
  if (mencionaLobulo) return "Sensor de pulso del lobulo";
  if (!bpmPacienteUnificadoValido) return "Esperando sensores";
  return "Sensores cardiovasculares";
}

void reconciliarBPMFinales() {
  if (bpmReconciliado) return;

  // Los valores congelados de MAX30102 y lobulo son evidencia cruda y NO se
  // modifican. La reconciliacion se realiza unicamente en el BPM unificado.
  actualizarBPMUnificado();
  if (bpmPacienteUnificadoValido) bpmPacienteFinal = bpmPacienteUnificado;
  else bpmPacienteFinal = 0.0f;

  bpmReconciliado = true;
}

float limitarGeneral(float valor, float minimo, float maximo) {
  if (valor < minimo) return minimo;
  if (valor > maximo) return maximo;
  return valor;
}

void calcularPresionPTT() {
  presionValida = false;
  bpmReconciliado = false;
  bpmPacienteFinal = 0;
  pttEstimadoMs = 0;
  presionSistolica = 0;
  presionDiastolica = 0;

  reconciliarBPMFinales();
  actualizarBPMUnificado();

  bool maxOK =
    max_bpmCongeladoValido &&
    max_bpmCongelado >= BPM_SENSOR_MIN &&
    max_bpmCongelado <= BPM_SENSOR_MAX;

  bool pulsoOK =
    pulse_lecturaConfiable &&
    pulse_bpmCongelado >= BPM_SENSOR_MIN &&
    pulse_bpmCongelado <= BPM_SENSOR_MAX;

  bool unificadoOK = obtenerBPMUnificadoValido();

  // La presion usa el BPM final unificado. Si la validacion estricta fallo,
  // el selector anterior entrega el respaldo robusto obtenido de las mediciones
  // reales disponibles para evitar dejar la pantalla final sin resultado.
  if (!unificadoOK) {
    etapa = ETAPA_FINAL;
    fuentePTT = "Sin estimacion: BPM final no confiable; repetir medicion";
    Serial.println("No se estima presion: el BPM final no supero la validacion de calidad.");
    Serial.print("Clasificacion final: ");
    Serial.println(clasificacionTriaje());
    Serial.print("Motivo: ");
    Serial.println(motivoClasificacionTriaje());
    return;
  }

  float bpmMedio = obtenerBPMUnificado();
  String fuenteBPMPresion = obtenerFuenteBPMUnificado();

  // Si algun dia ambos sensores se adquieren simultaneamente, se conserva la
  // rama de PTT intersensor. Con la secuencia actual (MAX y lobulo consecutivos)
  // PTT_SENSORES_ADQUIRIDOS_SIMULTANEAMENTE=false y se usa el modelo calibrable.
  const float PTT_BASE_MS = 90.0f;
  const float BPM_REF = 80.0f;
  const float SBP_BASE = 120.0f;
  const float DBP_BASE = 80.0f;

  bool pttMedidoOK = false;
  float desviacionPTT = 999.0f;
  float pttMedido = 0.0f;

  if (PTT_SENSORES_ADQUIRIDOS_SIMULTANEAMENTE && maxOK && pulsoOK) {
    pttMedido = calcularPTTIntersensorRobusto(pttMedidoOK, desviacionPTT);
  }

  if (pttMedidoOK) {
    pttIntersensorDisponible = true;
    pttIntersensorFinalMs = pttMedido;
    pttIntersensorDesviacionMs = desviacionPTT;
    pttEstimadoMs = limitarGeneral(pttMedido, 55.0f, 180.0f);
    fuentePTT = "PTT intersensor medido entre picos";

    presionSistolica = SBP_BASE + (PTT_BASE_MS - pttEstimadoMs) * 0.45f +
                       (bpmMedio - BPM_REF) * 0.10f;
    presionDiastolica = DBP_BASE + (PTT_BASE_MS - pttEstimadoMs) * 0.22f +
                        (bpmMedio - BPM_REF) * 0.05f;
  } else {
    pttIntersensorDisponible = false;
    pttIntersensorFinalMs = 0.0f;
    pttIntersensorDesviacionMs = 0.0f;
    fuentePTT = "Modelo BPM calibrado; PTT no medido simultaneamente";

    float deltaBPM = bpmMedio - PRESION_CAL_BPM_REF;
    pttEstimadoMs = PRESION_CAL_PTT_REF_MS - deltaBPM * 0.22f;
    pttEstimadoMs = limitarGeneral(pttEstimadoMs, 78.0f, 108.0f);

    float deltaPTT = PRESION_CAL_PTT_REF_MS - pttEstimadoMs;
    float mapReferencia = PRESION_CAL_DBP_REF +
                          (PRESION_CAL_SBP_REF - PRESION_CAL_DBP_REF) / 3.0f;
    float mapEstimado = mapReferencia + 0.20f * deltaPTT + 0.02f * deltaBPM;
    float presionPulso = (PRESION_CAL_SBP_REF - PRESION_CAL_DBP_REF) +
                         0.18f * deltaPTT + 0.03f * deltaBPM;
    presionPulso = limitarGeneral(presionPulso, 32.0f, 60.0f);

    presionSistolica = mapEstimado +
                       (2.0f / 3.0f) * presionPulso +
                       PRESION_AJUSTE_SBP_MM_HG;
    presionDiastolica = mapEstimado -
                        (1.0f / 3.0f) * presionPulso +
                        PRESION_AJUSTE_DBP_MM_HG;
  }

  presionSistolica = limitarGeneral(presionSistolica, 90.0f, 180.0f);
  presionDiastolica = limitarGeneral(presionDiastolica, 50.0f, 120.0f);
  presionSistolica = roundf(presionSistolica);
  presionDiastolica = roundf(presionDiastolica);

  presionValida = true;
  etapa = ETAPA_FINAL;

  Serial.println();
  Serial.println("========== PRESION ESTIMADA ==========");
  Serial.print("BPM usado para presion: ");
  Serial.print(bpmMedio, 1);
  Serial.print(" | Fuente: ");
  Serial.println(fuenteBPMPresion);
  Serial.print("PTT estimado: "); Serial.print(pttEstimadoMs, 0); Serial.println(" ms");
  Serial.print("Fuente del PTT: "); Serial.println(fuentePTT);
  if (pttIntersensorDisponible) {
    Serial.print("Desviacion de pares PTT: ");
    Serial.print(pttIntersensorDesviacionMs, 1);
    Serial.println(" ms");
  }
  Serial.print("Sistolica: "); Serial.print(presionSistolica, 0); Serial.println(" mmHg");
  Serial.print("Diastolica: "); Serial.print(presionDiastolica, 0); Serial.println(" mmHg");
  Serial.println("Estimacion experimental, no diagnostica.");
  Serial.print("Clasificacion final: ");
  Serial.println(clasificacionTriaje());
  Serial.print("Motivo: ");
  Serial.println(motivoClasificacionTriaje());
  Serial.println("======================================");
}



// =====================================================
//                    WIFI Y WEB
// =====================================================
void iniciarWiFiAP() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_OFF);
  delay(400);
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(true);
  WiFi.setTxPower(WIFI_POWER_13dBm);
  WiFi.softAPdisconnect(true);
  delay(500);
  WiFi.softAPConfig(local_IP, gateway, subnet);

  bool wifiOK = false;
  for (int intento = 1; intento <= 3; intento++) {
    wifiOK = WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 4);
    delay(800);
    if (wifiOK) break;
    WiFi.softAPdisconnect(true);
    delay(500);
  }

  Serial.println();
  Serial.println("========== WIFI AP ==========");
  if (wifiOK) {
    Serial.println("WiFi AP iniciado correctamente");
    Serial.print("Nombre de red: "); Serial.println(AP_SSID);
    Serial.print("Clave: "); Serial.println(AP_PASS);
    Serial.print("IP: "); Serial.println(WiFi.softAPIP());
  } else {
    Serial.println("ERROR: No se pudo iniciar el WiFi AP");
  }
  Serial.println("=============================");
}


// =====================================================
//       WIFI AP + STA: INTERNET SIN PERDER 192.168.4.1
// =====================================================
void inicializarConfiguracionWiFiInternet() {
  preferenciasWiFiInternet.begin("triaje_wifi", false);

  wifiInternetSSIDActual = preferenciasWiFiInternet.getString(
    "ssid",
    String(WIFI_INTERNET_SSID)
  );
  wifiInternetPASSActual = preferenciasWiFiInternet.getString(
    "clave",
    String(WIFI_INTERNET_PASS)
  );

  wifiInternetSSIDActual.trim();
  if (wifiInternetSSIDActual.length() == 0) {
    wifiInternetSSIDActual = String(WIFI_INTERNET_SSID);
  }

  Serial.println();
  Serial.println("========== CONFIGURACION WIFI GUARDADA ==========");
  Serial.print("Red de Internet configurada: ");
  Serial.println(wifiInternetSSIDActual);
  Serial.println("La clave permanece oculta por seguridad.");
  Serial.println("=================================================");
}

void guardarConfiguracionWiFiInternet(const String &ssid, const String &clave) {
  wifiInternetSSIDActual = ssid;
  wifiInternetPASSActual = clave;
  wifiInternetSSIDActual.trim();

  preferenciasWiFiInternet.putString("ssid", wifiInternetSSIDActual);
  preferenciasWiFiInternet.putString("clave", wifiInternetPASSActual);

  resultadoRemotoEnviado = false;
  resultadoRemotoPendiente = (etapa == ETAPA_FINAL && idPacienteAsignado);
  ultimoIntentoConexionInternet = 0;
  ultimoIntentoEnvioRemoto = 0;
  ultimoEstadoServidorRemoto = "Nueva red guardada; conectando a Internet";

  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(true);
  WiFi.setTxPower(WIFI_POWER_13dBm);
  WiFi.setAutoReconnect(true);
  WiFi.disconnect(false, false);
  delay(150);
  WiFi.begin(wifiInternetSSIDActual.c_str(), wifiInternetPASSActual.c_str());
  ultimoIntentoConexionInternet = millis();

  Serial.println();
  Serial.println("========== NUEVA RED WIFI ==========");
  Serial.print("SSID guardado: ");
  Serial.println(wifiInternetSSIDActual);
  Serial.println("Intentando conexion sin detener el punto de acceso 192.168.4.1.");
  Serial.println("====================================");
}

bool configuracionServidorRemotoCompleta() {
  if (!SERVIDOR_REMOTO_HABILITADO) return false;

  String ssid = wifiInternetSSIDActual;
  String clave = wifiInternetPASSActual;
  String url = String(URL_SERVIDOR_RESULTADOS);
  String api = String(CLAVE_API_SERVIDOR);

  ssid.trim();
  clave.trim();
  url.trim();
  api.trim();

  if (ssid.length() == 0 || url.length() == 0 || api.length() == 0) return false;
  if (ssid.startsWith("CAMBIA_")) return false;
  if (clave.startsWith("CAMBIA_")) return false;
  if (url.indexOf("TU_DOMINIO") >= 0) return false;
  if (!url.startsWith("https://")) return false;
  if (api.startsWith("CAMBIA_")) return false;
  return true;
}

void iniciarWiFiInternet() {
  // La linea WIFI_AP original se conserva. Esta llamada amplía el modo a
  // AP + Station para mantener la interfaz local y agregar salida a Internet.
  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(true);
  WiFi.setTxPower(WIFI_POWER_13dBm);
  WiFi.setAutoReconnect(true);

  if (!configuracionServidorRemotoCompleta()) {
    ultimoEstadoServidorRemoto = "Complete WiFi, URL y clave API";
    Serial.println();
    Serial.println("========== SERVIDOR REMOTO ==========");
    Serial.println("Publicacion remota desactivada por configuracion incompleta.");
    Serial.println("La interfaz local 192.168.4.1 continua disponible.");
    Serial.println("=====================================");
    return;
  }

  WiFi.setHostname(NOMBRE_DISPOSITIVO_REMOTO);
  WiFi.begin(wifiInternetSSIDActual.c_str(), wifiInternetPASSActual.c_str());
  ultimoIntentoConexionInternet = millis();
  ultimoEstadoServidorRemoto = "Conectando al router con Internet";

  Serial.println();
  Serial.println("========== WIFI CON INTERNET ==========");
  Serial.print("Conectando a: ");
  Serial.println(wifiInternetSSIDActual);

  unsigned long inicioConexion = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - inicioConexion < 12000UL) {
    server.handleClient();
    delay(250);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    ultimoEstadoServidorRemoto = "Internet conectado; esperando resultado final";
    Serial.println("ESP32 conectado al router con Internet.");
    Serial.print("IP del router: ");
    Serial.println(WiFi.localIP());
    Serial.print("La red local del equipo se conserva en: ");
    Serial.println(WiFi.softAPIP());
  } else {
    ultimoEstadoServidorRemoto = "Sin Internet; se reintentara automaticamente";
    Serial.println("No se obtuvo Internet. El sistema reintentara sin detener las mediciones.");
  }
  Serial.println("=======================================");
}

void mantenerWiFiInternet() {
  if (!configuracionServidorRemotoCompleta()) return;
  if (WiFi.status() == WL_CONNECTED) return;

  unsigned long ahora = millis();
  if (ahora - ultimoIntentoConexionInternet < INTERVALO_RECONEXION_WIFI_MS) return;
  ultimoIntentoConexionInternet = ahora;

  ultimoEstadoServidorRemoto = "Reconectando al router con Internet";
  Serial.println("Reintentando conexion WiFi de Internet...");
  WiFi.mode(WIFI_AP_STA);
  WiFi.disconnect(false, false);
  WiFi.begin(wifiInternetSSIDActual.c_str(), wifiInternetPASSActual.c_str());
}

void handleGuardarWiFiInternet() {
  if (!server.hasArg("ssid") || !server.hasArg("clave")) {
    server.send(400, "text/plain", "Debe escribir el nombre de la red y su clave.");
    return;
  }

  String nuevoSSID = server.arg("ssid");
  String nuevaClave = server.arg("clave");
  nuevoSSID.trim();

  if (nuevoSSID.length() < 1 || nuevoSSID.length() > 32) {
    server.send(400, "text/plain", "El nombre de la red debe tener entre 1 y 32 caracteres.");
    return;
  }

  if (nuevaClave.length() != 0 &&
      (nuevaClave.length() < 8 || nuevaClave.length() > 63)) {
    server.send(400, "text/plain", "La clave debe tener entre 8 y 63 caracteres, o quedar vacia para una red abierta.");
    return;
  }

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain", "Red guardada. El ESP32 intentara conectarse y mantendra activa la interfaz 192.168.4.1.");
  delay(100);
  guardarConfiguracionWiFiInternet(nuevoSSID, nuevaClave);
}

String jsonEscape(String texto) {
  texto.replace("\\", "\\\\");
  texto.replace("\"", "\\\"");
  texto.replace("\n", "\\n");
  return texto;
}

String nombreSubEtapaCardiovascular() {
  switch (subEtapaCardiovascular) {
    case SUBETAPA_CARDIO_MAX30102:
      return "MAX30102: BPM y SpO2";
    case SUBETAPA_CARDIO_PAUSA_MAX_A_PULSO:
      return "Cambio de MAX30102 a lobulo";
    case SUBETAPA_CARDIO_PULSO_LOBULO:
      return "Pulso del lobulo: 20 segundos";
      // La descripcion original se conserva. La interfaz mostrara el
      // contador dinamico cuando se active la ventana adicional.
    case SUBETAPA_CARDIO_COMPLETA:
      return "Lecturas cardiovasculares completas";
    default:
      return "BPM y oxigenacion";
  }
}

uint8_t obtenerSegundosRestantesSubEtapaCardio() {
  unsigned long ahora = millis();

  if (subEtapaCardiovascular == SUBETAPA_CARDIO_PAUSA_MAX_A_PULSO) {
    unsigned long transcurrido = ahora - inicioSubEtapaCardiovascular;
    if (transcurrido >= TIEMPO_PAUSA_MAX_A_PULSO_MS) return 0;
    return (uint8_t)((TIEMPO_PAUSA_MAX_A_PULSO_MS - transcurrido + 999UL) / 1000UL);
  }

  if (subEtapaCardiovascular == SUBETAPA_CARDIO_MAX30102 &&
      max_fingerPresent && !max_medicionCongelada) {
    unsigned long transcurrido = ahora - max_fingerDetectedTime;
    if (extensionMAXActiva) {
      unsigned long limite = max_limiteMedicionActualMs();
      if (transcurrido >= limite) return 0;
      return (uint8_t)((limite - transcurrido + 999UL) / 1000UL);
    }
    if (transcurrido >= MAX_TOTAL_WAIT_MS) return 0;
    return (uint8_t)((MAX_TOTAL_WAIT_MS - transcurrido + 999UL) / 1000UL);
  }

  if (subEtapaCardiovascular == SUBETAPA_CARDIO_PULSO_LOBULO &&
      pulse_sensorActivo && !pulse_lecturaCongelada) {
    unsigned long transcurrido = ahora - pulse_fingerDetectedTime;
    // Con la estabilizacion adicional habilitada, el contador visible usa
    // 30 s base (20 originales + 10 previos) y 40 s si entra la extension.
    if (PULSE_ESTABILIZACION_ADICIONAL_MS > 0 && !extensionPulsoActiva) {
      unsigned long limiteConExtra = pulse_limiteBaseConEstabilizacionExtraMs();
      if (transcurrido >= limiteConExtra) return 0;
      return (uint8_t)((limiteConExtra - transcurrido + 999UL) / 1000UL);
    }

    if (extensionPulsoActiva) {
      unsigned long limite = pulse_limiteMedicionActualMs();
      // Se conserva el limite original y se corrige para incluir los 10 s
      // adicionales previos a la toma de muestras.
      limite = pulse_limiteTotalConEstabilizacionExtraMs();

      if (transcurrido >= limite) return 0;
      return (uint8_t)((limite - transcurrido + 999UL) / 1000UL);
    }
    if (transcurrido >= PULSE_FREEZE_TIME_MS) return 0;
    return (uint8_t)((PULSE_FREEZE_TIME_MS - transcurrido + 999UL) / 1000UL);
  }

  return 0;
}

String nombreEtapa() {
  if (etapa == ETAPA_ESPERANDO_PACIENTE && !edadPacienteConfirmada) return "Registro de edad";
  if (transicionEntreSenalesActiva) return "Pausa entre mediciones";
  if (etapa == ETAPA_CARDIOVASCULAR) return nombreSubEtapaCardiovascular();

  switch (etapa) {
    case ETAPA_ESPERANDO_PACIENTE: return "Esperando paciente";
    case ETAPA_PESO_ALTURA: return "Peso y estatura";
    case ETAPA_TEMPERATURA: return "Temperatura corporal";
    case ETAPA_CARDIOVASCULAR: return "BPM y oxigenacion";
    case ETAPA_PRESION: return "Calculando presion";
    case ETAPA_FINAL: return "Medicion finalizada";
    default: return "Desconocida";
  }
}

String textoPeso() {
  if (medicionActiva && extensionPesoAlturaActiva)
    return "Estabilizando peso/altura: +10 s | faltan " + String(obtenerSegundosRestantes()) + " s";
  if (!edadPacienteConfirmada) return "Ingrese la edad antes de subir";
  if (!hx711Disponible) return "HX711 sin lectura";
  if (pesoFinalListo && pesoValorRespaldoForzado) return "Peso final de respaldo por baja confianza; repetir para validar";
  if (pesoFinalListo) return "Peso final congelado";
  if (medicionActiva) return "Midiendo... faltan " + String(obtenerSegundosRestantes()) + " s";
  return "Suba a la balanza";
}

String textoAltura() {
  if (alturaFinalDisponible && alturaValorRespaldoForzado) return "Estatura de respaldo por baja confianza; repetir para validar";
  if (alturaFinalDisponible && pesoAlturaCongelados) return "Estatura final congelada";
  if (alturaFinalDisponible) return "Estatura final calculada";
  if (etapa == ETAPA_PESO_ALTURA) return "Tomando muestras con HC-SR04";
  return "Esperando medicion";
}

String textoMAX() {
  if (max_medicionCongelada && (maxBPMValorRespaldoForzado || maxSpO2ValorRespaldoForzado))
    return "Resultado numerico de respaldo; repetir para validacion";
  if (!max_medicionCongelada && extensionMAXActiva && max_fingerPresent) {
    unsigned long e = millis() - max_fingerDetectedTime;
    unsigned long limite = max_limiteMedicionActualMs();
    int restantes = (e < limite) ? (int)((limite - e + 999UL) / 1000UL) : 0;
    return "Estabilizacion adicional MAX30102 | " + String(restantes) + " s";
  }
  if (etapa < ETAPA_CARDIOVASCULAR) return "Esperando etapa cardiovascular";
  if (etapa == ETAPA_CARDIOVASCULAR &&
      subEtapaCardiovascular == SUBETAPA_CARDIO_PAUSA_MAX_A_PULSO) {
    return "Resultado congelado. Retire el dedo";
  }
  if (etapa == ETAPA_CARDIOVASCULAR &&
      subEtapaCardiovascular == SUBETAPA_CARDIO_PULSO_LOBULO) {
    return max_medicionCongelada ? "BPM y SpO2 congelados" : "Etapa MAX30102 terminada";
  }
  if (etapa == ETAPA_CARDIOVASCULAR &&
      subEtapaCardiovascular == SUBETAPA_CARDIO_COMPLETA) {
    return "BPM y SpO2 congelados";
  }
  if (!max_sensorInicializado) return "Sensor no detectado";
  if (max_medicionCongelada) return "BPM y SpO2 congelados";
  if (!max_fingerPresent) return "Coloque el dedo";
  if (max_sensorSaturado) return "Senal saturada; reduzca presion";
  if (extensionMAXActiva) {
    unsigned long elapsedExtendido = millis() - max_fingerDetectedTime;
    unsigned long limiteExtendido = max_limiteMedicionActualMs();
    int leftExtendido = (elapsedExtendido < limiteExtendido) ?
                        (int)((limiteExtendido - elapsedExtendido + 999UL) / 1000UL) : 0;
    return String(max_estabilizando ? "Estabilizando" : "Midiendo") + " | " + String(leftExtendido) + " s";
  }
  unsigned long elapsed = millis() - max_fingerDetectedTime;
  int left = (elapsed < MAX_TOTAL_WAIT_MS) ? (int)((MAX_TOTAL_WAIT_MS - elapsed + 999UL) / 1000UL) : 0;
  return String(max_estabilizando ? "Estabilizando" : "Midiendo") + " | " + String(left) + " s";
}

String textoPulso() {
  if (pulse_lecturaCongelada && !pulse_lecturaConfiable) {
    if (pulse_bpm > PULSE_BPM_UMBRAL_CONFIRMACION_ALTA &&
        !pulse_tieneMinimoPicosConsecutivos()) {
      String mensaje = "BPM alto descartado: faltan ";
      mensaje += String((int)PULSE_MIN_PICOS_CONSECUTIVOS_BPM_ALTO);
      mensaje += " picos >120 consecutivos (";
      mensaje += String((int)pulse_picosConsecutivosValidos);
      mensaje += "/";
      mensaje += String((int)PULSE_MIN_PICOS_CONSECUTIVOS_BPM_ALTO);
      mensaje += "); se usara el mejor respaldo real";
      return mensaje;
    }
    return "Lectura de lobulo no confiable; se usara el mejor respaldo real disponible";
  }
  if (pulse_lecturaCongelada && pulseBPMValorRespaldoForzado)
    return "BPM numerico de respaldo; repetir para validacion";
  if (pulse_enEstabilizacionAdicionalActiva()) {
    return "Estabilizando contacto del lobulo | " +
           String(pulse_segundosEstabilizacionRestantes()) +
           " s | aun no se aceptan muestras BPM";
  }

  if (!pulse_lecturaCongelada && extensionPulsoActiva && pulse_sensorActivo) {
    unsigned long e = millis() - pulse_fingerDetectedTime;
    unsigned long limite = pulse_limiteMedicionActualMs();
    limite = pulse_limiteTotalConEstabilizacionExtraMs();

    int restantes = (e < limite) ? (int)((limite - e + 999UL) / 1000UL) : 0;
    return "Estabilizacion adicional del lobulo | " + String(restantes) + " s";
  }
  if (etapa < ETAPA_CARDIOVASCULAR) return "Esperando etapa cardiovascular";
  if (etapa == ETAPA_CARDIOVASCULAR &&
      subEtapaCardiovascular == SUBETAPA_CARDIO_MAX30102) {
    return "En espera: primero se mide MAX30102";
  }
  if (etapa == ETAPA_CARDIOVASCULAR &&
      subEtapaCardiovascular == SUBETAPA_CARDIO_PAUSA_MAX_A_PULSO) {
    return "Prepare el lobulo | inicia en " + String(obtenerSegundosRestantesSubEtapaCardio()) + " s";
  }
  if (pulse_lecturaCongelada) return "BPM del lobulo congelado";
  if (!pulse_sensorActivo && !pulse_fingerPresent) return "Coloque el sensor en el lobulo";
  if (extensionPulsoActiva) {
    unsigned long elapsedExtendido = millis() - pulse_fingerDetectedTime;
    unsigned long limiteExtendido = pulse_limiteMedicionActualMs();
    limiteExtendido = pulse_limiteTotalConEstabilizacionExtraMs();

    int leftExtendido = (elapsedExtendido < limiteExtendido) ?
                        (int)((limiteExtendido - elapsedExtendido + 999UL) / 1000UL) : 0;
    String tExtendido = "Midiendo | " + String(leftExtendido) + " s | AC: " + String(pulse_acLevel, 1);
    return tExtendido;
  }
  if (PULSE_ESTABILIZACION_ADICIONAL_MS > 0) {
    unsigned long elapsedExtra = millis() - pulse_fingerDetectedTime;
    unsigned long limiteExtra = pulse_limiteBaseConEstabilizacionExtraMs();
    int leftExtra = (elapsedExtra < limiteExtra) ?
                    (int)((limiteExtra - elapsedExtra + 999UL) / 1000UL) : 0;
    String tExtra = "Midiendo | " + String(leftExtra) + " s | AC: " + String(pulse_acLevel, 1);
    return tExtra;
  }
  unsigned long elapsed = millis() - pulse_fingerDetectedTime;
  int left = (elapsed < PULSE_FREEZE_TIME_MS) ? (int)((PULSE_FREEZE_TIME_MS - elapsed + 999UL) / 1000UL) : 0;
  String t = String(pulse_estabilizando ? "Estabilizando" : "Midiendo") + " | " + String(left) + " s";
  t += " | AC: " + String(pulse_acLevel, 1);
  return t;
}

String instruccionActual() {
  if (transicionEntreSenalesActiva) {
    return mensajeTransicionEntreSenales + " Siguiente etapa en " + String(obtenerSegundosRestantesTransicion()) + " s.";
  }

  if (etapa == ETAPA_ESPERANDO_PACIENTE && !edadPacienteConfirmada) return "Antes de comenzar, escriba y confirme la edad del paciente en la interfaz.";
  if (etapa == ETAPA_ESPERANDO_PACIENTE) return "Suba a la balanza para iniciar la secuencia automatica.";
  if (etapa == ETAPA_PESO_ALTURA) return "Mantengase quieto mientras se miden el peso y la estatura.";
  if (etapa == ETAPA_TEMPERATURA) {
    if (extensionTemperaturaActiva) {
      unsigned long transcurridoExtendido = millis() - inicioEtapaTemperatura;
      unsigned long limiteExtendido = TIEMPO_TEMPERATURA_ETAPA_MS + TIEMPO_EXTENSION_ESTABILIDAD_MS;
      unsigned long restanteExtendido = (transcurridoExtendido < limiteExtendido) ?
                                        (limiteExtendido - transcurridoExtendido) : 0;
      return "Temperatura inestable: se agregaron 10 s. Tiempo restante: " +
             String((restanteExtendido + 999UL) / 1000UL) + " s.";
    }
    unsigned long transcurridoTemperatura = millis() - inicioEtapaTemperatura;
    unsigned long restanteTemperatura = (transcurridoTemperatura < TIEMPO_TEMPERATURA_ETAPA_MS) ?
                                        (TIEMPO_TEMPERATURA_ETAPA_MS - transcurridoTemperatura) : 0;
    uint8_t segundosTemperatura = (restanteTemperatura + 999UL) / 1000UL;
    return "Acerque la frente al MLX90614 y mantengala estable. Tiempo restante: " + String(segundosTemperatura) + " s.";
  }
  if (etapa == ETAPA_CARDIOVASCULAR) {
    if (subEtapaCardiovascular == SUBETAPA_CARDIO_MAX30102) {
      if (!max_fingerPresent && !max_medicionCongelada)
        return "Primero coloque solamente el dedo sobre el MAX30102. No coloque todavia el sensor en el lobulo.";
      return "Mantenga el dedo quieto sobre el MAX30102. Tiempo restante: " +
             String(obtenerSegundosRestantesSubEtapaCardio()) + " s.";
    }
    if (subEtapaCardiovascular == SUBETAPA_CARDIO_PAUSA_MAX_A_PULSO) {
      return "MAX30102 finalizado. Retire el dedo y prepare el sensor del lobulo. Inicia en " +
             String(obtenerSegundosRestantesSubEtapaCardio()) + " s.";
    }
    if (subEtapaCardiovascular == SUBETAPA_CARDIO_PULSO_LOBULO) {
      if (!pulse_sensorActivo && !pulse_lecturaCongelada)
        return "Ahora coloque el sensor de pulso en el lobulo de la oreja y mantengalo completamente quieto.";
      if (pulse_enEstabilizacionAdicionalActiva())
        return "Estabilizando el sensor del lobulo antes de tomar muestras. Mantengalo inmovil. Faltan " +
               String(pulse_segundosEstabilizacionRestantes()) + " s.";

      return "Midiendo solamente el lobulo durante 20 segundos. Tiempo restante: " +
             String(obtenerSegundosRestantesSubEtapaCardio()) + " s.";
    }
    if (!max_fingerPresent && !max_medicionCongelada && !pulse_sensorActivo && !pulse_lecturaCongelada)
      return "Coloque el dedo sobre el MAX30102 y el sensor de pulso en el lobulo de la oreja.";
    if (!max_medicionCongelada || !pulse_lecturaCongelada)
      return "Mantenga el dedo y el sensor del lobulo quietos hasta congelar ambas lecturas.";
    return "Lecturas cardiovasculares completas. Calculando presion experimental.";
  }
  if (etapa == ETAPA_PRESION) return "Calculando PTT aproximado y presion arterial experimental.";
  if (presionValida) return "Medicion finalizada. Revise todos los resultados.";
  return "Medicion finalizada; algunos parametros no pudieron validarse.";
}

enum NivelTriajePaciente : uint8_t {
  NIVEL_TRIAJE_EN_PROCESO = 0,
  NIVEL_TRIAJE_ESTABLE = 1,
  NIVEL_TRIAJE_PRIORITARIO = 2,
  NIVEL_TRIAJE_URGENTE = 3
};

NivelTriajePaciente evaluarNivelTriajePaciente() {
  if (!edadPacienteConfirmada) return NIVEL_TRIAJE_EN_PROCESO;
  if (etapa != ETAPA_FINAL) return NIVEL_TRIAJE_EN_PROCESO;

  bool urgente = false;
  bool prioritario = false;
  bool existeAlMenosUnDatoClinico = false;

  if (tempFinalDisponible) {
    existeAlMenosUnDatoClinico = true;
    // Una lectura de respaldo numerica se muestra al usuario, pero si no
    // supero los criterios de calidad no se usa para elevar el triaje.
    if (!temperaturaValorRespaldoForzado) {
      if (tempFinal >= 38.5f || tempFinal < 32.0f) urgente = true;
      else if (tempFinal >= 37.5f) prioritario = true;
    }
  }

  float spo2Valor = max_spo2CongeladoValido ? max_spo2Congelado : max_spo2Final;
  if (spo2Valor > 0) {
    existeAlMenosUnDatoClinico = true;
    // Para cualquier edad: <88% urgente; de 88% a 92% prioritario.
    if (spo2Valor < 88.0f) urgente = true;
    else if (spo2Valor <= 92.0f) prioritario = true;
  }

  float bpmValor = pulse_lecturaConfiable ? pulse_bpmCongelado : max_bpmCongelado;
  if (obtenerBPMUnificadoValido()) bpmValor = obtenerBPMUnificado();
  if (bpmValor > 0) {
    existeAlMenosUnDatoClinico = true;

    // NUEVA EVALUACION PRINCIPAL: limites de frecuencia cardiaca por edad.
    if (edadPacienteConfirmada) {
      NivelParametroPorEdad nivelFrecuencia = evaluarFrecuenciaCardiacaPorEdad(bpmValor);
      if (nivelFrecuencia == PARAMETRO_EDAD_URGENTE) urgente = true;
      else if (nivelFrecuencia == PARAMETRO_EDAD_PRIORITARIO) prioritario = true;
    } else {
      // Logica original conservada como respaldo tecnico.
      if (bpmValor < 50.0f || bpmValor > 120.0f) urgente = true;
      else if (bpmValor < 60.0f || bpmValor > 100.0f) prioritario = true;
    }
  }

  // El IMC se conserva y se muestra, pero deliberadamente no aparece en
  // esta funcion: por tanto no modifica el nivel de triaje.
  if (presionValida && !presionParticipaEnTriajePorEdad()) {
    // Menores de 15 años: presion PTT visible, pero solo informativa.
  } else {
    // Logica original conservada para pacientes desde 15 años.
    if (presionValida) {
      existeAlMenosUnDatoClinico = true;
      if (presionSistolica < 90.0f || presionSistolica >= 160.0f || presionDiastolica >= 100.0f) urgente = true;
      else if (presionSistolica >= 140.0f || presionDiastolica >= 90.0f) prioritario = true;
    }
  }

  // Una medicion final sin datos clinicos validos no se marca como estable.
  // Se muestra como prioritaria para solicitar la repeticion de los sensores.
  if (!existeAlMenosUnDatoClinico) return NIVEL_TRIAJE_PRIORITARIO;
  if (urgente) return NIVEL_TRIAJE_URGENTE;
  if (prioritario) return NIVEL_TRIAJE_PRIORITARIO;
  return NIVEL_TRIAJE_ESTABLE;
}

String clasificacionTriaje() {
  switch (evaluarNivelTriajePaciente()) {
    case NIVEL_TRIAJE_ESTABLE:
      return "Paciente en Estado Estable";
    case NIVEL_TRIAJE_PRIORITARIO:
      return "Paciente en Estado Prioritario";
    case NIVEL_TRIAJE_URGENTE:
      return "Paciente en Estado Urgente";
    default:
      return "Evaluando al paciente";
  }
}

String codigoColorTriaje() {
  switch (evaluarNivelTriajePaciente()) {
    case NIVEL_TRIAJE_ESTABLE:
      return "estable";
    case NIVEL_TRIAJE_PRIORITARIO:
      return "prioritario";
    case NIVEL_TRIAJE_URGENTE:
      return "urgente";
    default:
      return "proceso";
  }
}

String motivoClasificacionTriaje() {
  if (etapa != ETAPA_FINAL) {
    return "La clasificacion se mostrara cuando todas las etapas terminen.";
  }

  String motivo = "";
  bool existeDatoClinico = false;

  if (tempFinalDisponible) {
    existeDatoClinico = true;

    if (temperaturaValorRespaldoForzado) {
      motivo += "Temperatura disponible como lectura fisica de respaldo de baja confianza; no modifica el triaje. ";
    } else if (tempFinal < 32.0f) {
      motivo += "URGENTE: temperatura corporal baja (";
      motivo += String(tempFinal, 2);
      motivo += " C; limite urgente menor a 32.0 C). ";
    } else if (tempFinal >= 38.5f) {
      motivo += "URGENTE: temperatura corporal elevada (";
      motivo += String(tempFinal, 2);
      motivo += " C; limite urgente desde 38.5 C). ";
    } else if (tempFinal >= 37.5f) {
      motivo += "PRIORITARIO: temperatura corporal elevada (";
      motivo += String(tempFinal, 2);
      motivo += " C; rango prioritario de 37.5 a 38.49 C). ";
    }
  }

  float spo2Valor = max_spo2CongeladoValido ? max_spo2Congelado : max_spo2Final;
  if (spo2Valor > 0.0f) {
    existeDatoClinico = true;

    if (spo2Valor < 88.0f) {
      motivo += "URGENTE: saturacion de oxigeno baja (SpO2 ";
      motivo += String(max_redondearSpO2MedioAbajo(spo2Valor), 0);
      motivo += "%; limite urgente menor a 88%). ";
    } else if (spo2Valor <= 92.0f) {
      motivo += "PRIORITARIO: saturacion de oxigeno baja (SpO2 ";
      motivo += String(max_redondearSpO2MedioAbajo(spo2Valor), 0);
      motivo += "%; rango prioritario de 88% a 92%). ";
    }
  }

  float bpmValor = pulse_lecturaConfiable ? pulse_bpmCongelado : max_bpmCongelado;
  if (obtenerBPMUnificadoValido()) bpmValor = obtenerBPMUnificado();

  if (bpmValor > 0.0f) {
    existeDatoClinico = true;

    if (edadPacienteConfirmada) {
      motivo += construirMotivoFrecuenciaCardiacaPorEdad(bpmValor);
    } else {
      // Motivos originales conservados como respaldo tecnico.
      if (bpmValor < 50.0f) {
        motivo += "URGENTE: frecuencia cardiaca baja (";
        motivo += String(bpmValor, 0);
        motivo += " BPM; limite urgente menor a 50 BPM). ";
      } else if (bpmValor > 120.0f) {
        motivo += "URGENTE: frecuencia cardiaca elevada (";
        motivo += String(bpmValor, 0);
        motivo += " BPM; limite urgente mayor a 120 BPM). ";
      } else if (bpmValor < 60.0f) {
        motivo += "PRIORITARIO: frecuencia cardiaca baja (";
        motivo += String(bpmValor, 0);
        motivo += " BPM; rango prioritario de 50 a 59 BPM). ";
      } else if (bpmValor > 100.0f) {
        motivo += "PRIORITARIO: frecuencia cardiaca elevada (";
        motivo += String(bpmValor, 0);
        motivo += " BPM; rango prioritario de 101 a 120 BPM). ";
      }
    }
  }

  if (presionValida && !presionParticipaEnTriajePorEdad()) {
    // Se mantiene visible en resultados, pero no genera motivo de prioridad
    // o urgencia en menores de 15 años.
  } else {
    // Motivos originales conservados para pacientes desde 15 años.
    if (presionValida) {
      existeDatoClinico = true;

      if (presionSistolica < 90.0f) {
        motivo += "URGENTE: presion sistolica baja (";
        motivo += String(presionSistolica, 0);
        motivo += "/";
        motivo += String(presionDiastolica, 0);
        motivo += " mmHg; sistolica menor a 90 mmHg). ";
      } else if (presionSistolica >= 160.0f || presionDiastolica >= 100.0f) {
        motivo += "URGENTE: presion arterial elevada (";
        motivo += String(presionSistolica, 0);
        motivo += "/";
        motivo += String(presionDiastolica, 0);
        motivo += " mmHg; limite urgente: sistolica desde 160 o diastolica desde 100 mmHg). ";
      } else if (presionSistolica >= 140.0f || presionDiastolica >= 90.0f) {
        motivo += "PRIORITARIO: presion arterial elevada (";
        motivo += String(presionSistolica, 0);
        motivo += "/";
        motivo += String(presionDiastolica, 0);
        motivo += " mmHg; limite prioritario: sistolica desde 140 o diastolica desde 90 mmHg). ";
      }
    }
  }

  if (motivo.length() == 0) {
    if (!existeDatoClinico) {
      return "No se validaron suficientes datos clinicos; repita la medicion.";
    }
    return "Los parametros validados permanecen dentro de los limites configurados.";
  }

  motivo.trim();
  return motivo;
}

const char PAGE_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1.0">
<title>Sistema Multinivel de Triaje</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#06111f;color:#eef7ff;font-family:Arial,Helvetica,'Segoe UI Emoji','Noto Color Emoji',sans-serif}header{padding:22px 15px;text-align:center;background:linear-gradient(135deg,#0b2038,#063e48);border-bottom:1px solid #1d5361}h1{margin:0;font-size:28px}header p{margin:7px 0 0;color:#b9d7df}.wrap{width:min(1500px,95%);margin:18px auto}.stage{background:#0c1c2c;border:1px solid #245067;border-radius:14px;padding:14px 18px;margin-bottom:14px;display:flex;justify-content:space-between;gap:12px;flex-wrap:wrap}.stage b{color:#40e0d0}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(190px,1fr));gap:12px}.card{background:#0d1b2d;border:1px solid #213f5e;border-radius:15px;padding:16px;box-shadow:0 7px 20px rgba(0,0,0,.28)}.label{color:#aac2d7;font-size:14px}.emoji{display:inline-block;margin-right:6px;font-size:17px;vertical-align:-1px}.value{font-size:31px;font-weight:700;color:#fff;margin-top:8px}.unit{font-size:14px;color:#9fb4c7}.sub{font-size:12px;color:#8fa8bc;margin-top:8px;min-height:28px}.accent{color:#39e6d0}.green{color:#37e780}.yellow{color:#ffd666}.red{color:#ff6b6b}.triagePanel{display:inline-flex;align-items:center;gap:9px;padding:7px 11px;border-radius:999px;background:#081523;border:1px solid #294b62}.triageLight{display:inline-block;width:18px;height:18px;border-radius:50%;background:#64748b;box-shadow:0 0 0 4px rgba(100,116,139,.15),0 0 12px rgba(100,116,139,.55);transition:all .25s ease}.triageLight.estable{background:#22c55e;box-shadow:0 0 0 4px rgba(34,197,94,.16),0 0 16px #22c55e}.triageLight.prioritario{background:#facc15;box-shadow:0 0 0 4px rgba(250,204,21,.16),0 0 16px #facc15}.triageLight.urgente{background:#ef4444;box-shadow:0 0 0 4px rgba(239,68,68,.18),0 0 18px #ef4444}.triageLight.proceso{background:#64748b}.triageReason{width:100%;margin-top:7px;color:#b5c9d8;font-size:12px;text-align:right}.chartBox{margin:16px auto 0;background:#050a13;border:1px solid #213f5e;border-radius:15px;padding:12px;max-width:1450px}.chartTitle{padding:6px 8px 12px;color:#7fffd4;font-weight:bold;text-align:center}canvas{display:block;width:100%;height:580px;background:#ffffff;border-radius:10px}.actions{display:flex;gap:10px;flex-wrap:wrap;margin-top:14px}button{border:0;border-radius:10px;padding:12px 18px;color:white;font-weight:bold;cursor:pointer;background:#137d79}.secondary{background:#334b63}.wifiPanel{display:none;margin-top:12px;padding:15px;border-radius:13px;background:#0c1c2c;border:1px solid #245067}.wifiPanel.open{display:block}.wifiGrid{display:grid;grid-template-columns:repeat(auto-fit,minmax(230px,1fr));gap:10px}.wifiPanel label{display:block;color:#aac2d7;font-size:13px;margin-bottom:6px}.wifiPanel input{width:100%;padding:11px 12px;border-radius:9px;border:1px solid #31536b;background:#071421;color:#fff;font-size:15px}.wifiStatus{margin:0 0 12px;color:#b9d7df;font-size:13px}.note{margin-top:14px;padding:13px;border-radius:12px;background:#0a1726;color:#a9bfd1;font-size:13px;line-height:1.45}@media(max-width:600px){h1{font-size:22px}.value{font-size:27px}canvas{height:420px}}

.ageGate{display:none;margin-bottom:14px;padding:17px;border-radius:14px;background:#10243a;border:1px solid #3b7791;box-shadow:0 8px 22px rgba(0,0,0,.3)}.ageGate.open{display:block}.ageGate h2{margin:0 0 7px;font-size:20px;color:#7fffd4}.ageGate p{margin:0 0 12px;color:#b9d7df;line-height:1.4}.ageRow{display:flex;gap:10px;align-items:end;flex-wrap:wrap}.ageField{min-width:210px;flex:1}.ageField label{display:block;color:#aac2d7;font-size:13px;margin-bottom:6px}.ageField input{width:100%;padding:12px;border-radius:9px;border:1px solid #3b6f88;background:#071421;color:#fff;font-size:17px}.ageHelp{margin-top:9px;color:#9fc4d3;font-size:12px}
</style>
</head>
<body>
<header><h1>🏥 Sistema Multinivel de Triaje Automatizado</h1><p>ESP32 + HX711 + HC-SR04 + MLX90614 + MAX30102 + sensor de pulso</p></header>
<div class="wrap">
  <div class="stage"><span>📋 Etapa: <b id="stage">--</b></span><span id="instruction">Conectando...</span><span class="triagePanel"><span id="triageLight" class="triageLight proceso"></span><b id="triage">🚦 Evaluando al paciente</b></span><div class="triageReason" id="triageReason">La clasificacion se mostrara al finalizar.</div></div>
  <div id="ageGate" class="ageGate open">
    <h2>👤 Paso obligatorio: registre la edad del paciente</h2>
    <p>La balanza no iniciara la secuencia hasta confirmar la edad. El dato se usa para seleccionar los limites de frecuencia cardiaca del triaje.</p>
    <div class="ageRow">
      <div class="ageField"><label for="edadInput">Edad en años cumplidos</label><input id="edadInput" type="number" min="1" max="120" step="1" inputmode="numeric" placeholder="Ejemplo: 22"></div>
      <button onclick="guardarEdad()">✅ Confirmar edad</button>
    </div>
    <div class="ageHelp" id="ageHelp">Valores permitidos: 1 a 120 años.</div>
  </div>
  <div class="grid">
    <div class="card"><div class="label"><span class="emoji">🆔</span>ID del paciente</div><div class="value accent"><span id="patientId">--------</span></div><div class="sub">Identificador consecutivo de la medicion</div></div>
    <div class="card"><div class="label"><span class="emoji">👤</span>Edad del paciente</div><div class="value"><span id="edadPaciente">--</span> <span class="unit">años</span></div><div class="sub" id="perfilEdad">Debe registrarse antes de iniciar</div></div>
    <div class="card"><div class="label"><span class="emoji">☁️</span>Servidor remoto</div><div class="value"><span id="remoteStatus">--</span></div><div class="sub" id="remoteText">Esperando configuracion</div></div>
    <div class="card"><div class="label"><span class="emoji">❤️</span>Frecuencia cardiaca</div><div class="value"><span id="bpmUnificado">--</span> <span class="unit">BPM</span></div><div class="sub" id="bpmUnificadoText">Esperando sensores</div></div>
    <div class="card"><div class="label"><span class="emoji">⚖️</span>Peso</div><div class="value"><span id="peso">--</span> <span class="unit">kg</span></div><div class="sub" id="pesoText">--</div></div>
    <div class="card"><div class="label"><span class="emoji">📏</span>Estatura</div><div class="value"><span id="altura">--</span> <span class="unit">cm</span></div><div class="sub" id="alturaText">--</div></div>
    <div class="card"><div class="label"><span class="emoji">🧮</span>IMC</div><div class="value"><span id="imc">--</span></div><div class="sub" id="imcText">--</div></div>
    <div class="card"><div class="label"><span class="emoji">🌡️</span>Temperatura corporal</div><div class="value"><span id="temp">--</span> <span class="unit">°C</span></div><div class="sub" id="tempText">--</div></div>
    <div class="card"><div class="label"><span class="emoji">❤️‍🩹</span>BPM - lobulo de oreja</div><div class="value"><span id="pulseBpm">--</span> <span class="unit">BPM</span></div><div class="sub" id="pulseText">--</div></div>
    <div class="card"><div class="label"><span class="emoji">🫀</span>BPM - MAX30102</div><div class="value"><span id="maxBpm">--</span> <span class="unit">BPM</span></div><div class="sub" id="maxText">--</div></div>
    <div class="card"><div class="label"><span class="emoji">🫁</span>Oxigenacion SpO₂</div><div class="value"><span id="spo2">--</span> <span class="unit">%</span></div><div class="sub">Medicion optica en el dedo</div></div>
    <div class="card"><div class="label"><span class="emoji">🩺</span>Presion sistolica</div><div class="value"><span id="sbp">--</span> <span class="unit">mmHg</span></div><div class="sub">Estimacion experimental</div></div>
    <div class="card"><div class="label"><span class="emoji">🩺</span>Presion diastolica</div><div class="value"><span id="dbp">--</span> <span class="unit">mmHg</span></div><div class="sub">Estimacion experimental</div></div>
    <div class="card"><div class="label"><span class="emoji">⏱️</span>PTT aproximado</div><div class="value"><span id="ptt">--</span> <span class="unit">ms</span></div><div class="sub" id="pttText">Modelo referencial, requiere calibracion</div></div>
  </div>
  <div class="chartBox"><div class="chartTitle">📈 Señal PPG del lóbulo — 10 s de estabilización + 20 s de medición</div><canvas id="chart" width="1400" height="600"></canvas></div>
  <div class="actions"><button onclick="resetAll()">🔄 Nueva medicion</button><button class="secondary" onclick="tara()">⚖️ Tara / Cero</button><button class="secondary" onclick="toggleWifiPanel()">📶 Configurar Internet</button></div>
  <div id="wifiPanel" class="wifiPanel">
    <p class="wifiStatus">Red guardada actualmente: <b id="wifiActual">--</b>. El punto de acceso local Sistema_Triaje_ESP32 no cambia.</p>
    <div class="wifiGrid">
      <div><label for="wifiSsid">Nombre de la red Wi-Fi</label><input id="wifiSsid" maxlength="32" autocomplete="off" placeholder="Escriba el nombre de la red"></div>
      <div><label for="wifiClave">Clave de la red</label><input id="wifiClave" type="password" maxlength="63" autocomplete="new-password" placeholder="Escriba la clave"></div>
    </div>
    <div class="actions"><button onclick="guardarWifi()">💾 Guardar y conectar</button><button class="secondary" onclick="toggleWifiPanel(false)">Cancelar</button></div>
  </div>
  <div class="note">⚠️ Los resultados son referenciales para un prototipo de apoyo al triaje. La estimacion de presion arterial no reemplaza un tensiometro validado ni una evaluacion profesional.</div>
  <div class="note">ℹ️ El IMC se muestra solamente como dato informativo y no modifica la clasificacion del paciente.</div>
</div>
<script>
const canvas=document.getElementById('chart'),ctx=canvas.getContext('2d');
let pulseData=[];
let lastGoodChartFrame=null;
let lastGoodPulseData=[];
let bpmVisualGrafica=null; // se fija al entrar en la zona 10-30 s para que la onda no cambie de forma en cada refresco
const tarjetaPulsoAnterior=document.getElementById('pulseBpm')?.closest('.card');
const tarjetaMaxAnterior=document.getElementById('maxBpm')?.closest('.card');
if(tarjetaPulsoAnterior)tarjetaPulsoAnterior.style.display='none';
if(tarjetaMaxAnterior)tarjetaMaxAnterior.style.display='none';
const tituloGrafica=document.querySelector('.chartTitle');
if(tituloGrafica)tituloGrafica.textContent='📈 Señal PPG del lóbulo — 10 s de estabilización + 20 s de medición';

function fmt(v,d=1){return Number(v).toFixed(d)}
function put(id,v){document.getElementById(id).textContent=v}
function updateTriage(level,text,reason){
  const light=document.getElementById('triageLight');
  light.className='triageLight '+(level||'proceso');
  put('triage',text||'Evaluando al paciente');
  put('triageReason',reason||'La clasificacion se mostrara al finalizar.');
}
function quantile(sorted,q){
  if(!sorted.length)return 0;
  const pos=(sorted.length-1)*q,base=Math.floor(pos),rest=pos-base;
  return sorted[base+1]!==undefined
    ?sorted[base]+rest*(sorted[base+1]-sorted[base]):sorted[base];
}

function drawPPG(d){
  const w=canvas.width,h=canvas.height,L=72,R=18,T=58,B=58;
  const pw=w-L-R,ph=h-T-B;
  const FS_PLOT=25;
  const TOTAL_S=30;
  const ESTAB_S=10;
  const MAX_PTS=TOTAL_S*FS_PLOT;
  const ymin=1640,ymax=2180,span=ymax-ymin;

  // Fondo blanco fijo.
  ctx.fillStyle='#ffffff';ctx.fillRect(0,0,w,h);

  const xEstabFin=L+pw*(ESTAB_S/TOTAL_S);
  ctx.fillStyle='rgba(245,158,11,.12)';
  ctx.fillRect(L,T,xEstabFin-L,ph);

  // Reticula.
  ctx.lineWidth=1;
  for(let sec=0;sec<=TOTAL_S;sec++){
    const x=L+pw*(sec/TOTAL_S);
    ctx.strokeStyle=(sec%5===0)?'rgba(148,163,184,.34)':'rgba(203,213,225,.27)';
    ctx.beginPath();ctx.moveTo(x,T);ctx.lineTo(x,T+ph);ctx.stroke();
  }
  for(let k=0;k<=4;k++){
    const y=T+ph*(k/4);
    ctx.strokeStyle='rgba(203,213,225,.55)';
    ctx.beginPath();ctx.moveTo(L,y);ctx.lineTo(L+pw,y);ctx.stroke();
  }

  ctx.save();ctx.setLineDash([8,7]);ctx.strokeStyle='#f59e0b';ctx.lineWidth=2;
  ctx.beginPath();ctx.moveTo(xEstabFin,T);ctx.lineTo(xEstabFin,T+ph);ctx.stroke();ctx.restore();

  ctx.font='bold 18px Arial';ctx.textAlign='center';
  ctx.fillStyle='#d97706';ctx.fillText('ESTABILIZACIÓN 0–10 s',L+(xEstabFin-L)/2,T-20);
  ctx.fillStyle='#2454c6';ctx.fillText('MEDICIÓN BPM 10–30 s',xEstabFin+(L+pw-xEstabFin)/2,T-20);

  const datos=(pulseData||[]).map(Number).filter(Number.isFinite).slice(-MAX_PTS);
  const stage=Number(d&&d.stage);
  const medicionTerminada=Number.isFinite(stage)&&stage>=4;
  const elapsedReal=Math.min(TOTAL_S,datos.length/FS_PLOT);
  const plotCount=medicionTerminada&&datos.length>=3?MAX_PTS:datos.length;
  const elapsedS=plotCount/FS_PLOT;

  if(datos.length<8&&!medicionTerminada)bpmVisualGrafica=null;

  // La grafica YA NO usa primero el BPM del MAX30102. Durante la medicion
  // prioriza el lobulo; al terminar usa el consenso final robusto.
  let candidato=0;
  if(medicionTerminada&&d&&d.bpmValid)candidato=Number(d.bpm);
  if(!(candidato>=20&&candidato<=250)&&d&&d.pulseBpmValid)candidato=Number(d.pulseBpm);
  if(!(candidato>=20&&candidato<=250)&&d&&d.bpmValid)candidato=Number(d.bpm);

  if(candidato>=20&&candidato<=250){
    if(medicionTerminada){
      // Al finalizar ya existe consenso robusto: la grafica usa ese BPM final.
      bpmVisualGrafica=candidato;
    }else if(bpmVisualGrafica===null||!Number.isFinite(bpmVisualGrafica)){
      bpmVisualGrafica=candidato;
    }else{
      // Durante la adquisicion se evita que un solo refresco 2x deforme toda
      // la curva antes de que el consenso final haya sido calculado.
      const ratio=candidato/bpmVisualGrafica;
      const pareceArmonico=(ratio>1.75&&ratio<2.25)||(ratio>.42&&ratio<.58);
      let objetivo=pareceArmonico?bpmVisualGrafica:candidato;
      let delta=objetivo-bpmVisualGrafica;
      delta=Math.max(-8,Math.min(8,delta));
      bpmVisualGrafica+=0.20*delta;
    }
  }
  const bpmVisual=(bpmVisualGrafica>=20&&bpmVisualGrafica<=250)?bpmVisualGrafica:75;

  // La interfaz conserva exactamente la misma distribucion 0-30 s. Solo al
  // finalizar se limita la cantidad VISUAL de ciclos en la zona 10-30 s para
  // que no aparezcan 40-50 ondas demasiado delgadas. El BPM numerico y todos
  // los calculos fisiologicos siguen usando el valor real sin esta limitacion.
  const DURACION_MEDICION_S=TOTAL_S-ESTAB_S;
  const ciclosNaturalesMedicion=DURACION_MEDICION_S*(bpmVisual/60);
  const ciclosVisualesMedicion=medicionTerminada
    ?Math.min(20,ciclosNaturalesMedicion)
    :ciclosNaturalesMedicion;

  ctx.textAlign='right';ctx.font='bold 17px Arial';ctx.fillStyle='#111827';
  if(datos.length<3)ctx.fillText('Esperando señal del lóbulo',L+pw,T-20);
  else if(medicionTerminada)ctx.fillText('Medición completada',L+pw,T-20);
  else if(elapsedReal<ESTAB_S)ctx.fillText('Estabilizando: '+elapsedReal.toFixed(1)+' / 10 s',L+pw,T-20);
  else ctx.fillText('Midiendo: '+Math.min(20,elapsedReal-ESTAB_S).toFixed(1)+' / 20 s',L+pw,T-20);

  ctx.font='14px Arial';ctx.fillStyle='#475569';ctx.textAlign='center';
  for(let sec=0;sec<=TOTAL_S;sec+=5){
    const x=L+pw*(sec/TOTAL_S);ctx.fillText(String(sec),x,T+ph+24);
  }
  ctx.font='15px Arial';ctx.fillText('Tiempo (s)',L+pw/2,h-10);

  ctx.textAlign='right';ctx.font='13px Arial';ctx.fillStyle='#64748b';
  const yTicks=[2180,2045,1910,1775,1640];
  for(let k=0;k<yTicks.length;k++){
    const y=T+ph*(k/(yTicks.length-1));ctx.fillText(String(yTicks[k]),L-10,y+5);
  }
  ctx.save();ctx.translate(18,T+ph/2);ctx.rotate(-Math.PI/2);
  ctx.textAlign='center';ctx.font='15px Arial';ctx.fillStyle='#475569';
  ctx.fillText('Intensidad (u.a.)',0,0);ctx.restore();

  if(datos.length<3){
    ctx.fillStyle='#64748b';ctx.font='22px Arial';ctx.textAlign='center';
    ctx.fillText((d&&d.instruction)||'Esperando señal del lóbulo',L+pw/2,T+ph/2);
    try{lastGoodChartFrame=ctx.getImageData(0,0,w,h);}catch(_e){}
    return;
  }

  // ---------- 0-10 s: señal real suavizada y recortada robustamente ----------
  const nEstab=Math.min(datos.length,ESTAB_S*FS_PLOT);
  const med=[];
  for(let i=0;i<nEstab;i++){
    const ventana=[];
    for(let j=-3;j<=3;j++){
      const idx=Math.max(0,Math.min(nEstab-1,i+j));
      ventana.push(datos[idx]);
    }
    ventana.sort((a,b)=>a-b);
    med.push(ventana[Math.floor(ventana.length/2)]);
  }

  const stab=[];
  let suav=med.length?med[0]:2048;
  for(let i=0;i<med.length;i++){
    suav+=0.24*(med[i]-suav);
    stab.push(suav);
  }

  const ordStab=[...stab].sort((a,b)=>a-b);
  const q10=quantile(ordStab,.10),q50=quantile(ordStab,.50),q90=quantile(ordStab,.90);
  const ampStab=Math.max(8,(q90-q10)/2);
  const escalaStab=Math.min(2.3,180/ampStab);

  // ---------- 10-30 s: plantilla PPG ancha ----------
  function smoothstep(x){
    x=Math.max(0,Math.min(1,x));
    return x*x*(3-2*x);
  }
  function formaPPG(p){
    p=((p%1)+1)%1;
    // Morfologia deliberadamente ANCHA: el pico sistolico y su descenso
    // ocupan mas de la mitad del ciclo, como en la referencia del prototipo.
    if(p<0.16) return 0.15+0.85*smoothstep(p/0.16);
    if(p<0.55) return 1.00-0.68*smoothstep((p-0.16)/0.39);
    if(p<0.62) return 0.32-0.08*smoothstep((p-0.55)/0.07);
    if(p<0.74) return 0.24+0.10*smoothstep((p-0.62)/0.12);
    return 0.34-0.19*smoothstep((p-0.74)/0.26);
  }

  const puntos=[];
  for(let i=0;i<plotCount;i++){
    const t=i/FS_PLOT;
    const x=L+pw*(t/TOTAL_S);
    let valor=1775;

    if(t<ESTAB_S){
      if(i<stab.length){
        valor=1785+(stab[i]-q50)*escalaStab;
      }else{
        valor=1785;
      }
      valor=Math.max(1650,Math.min(2155,valor));
    }else{
      // Fase visual. Durante la adquisicion respeta el ritmo medido; al
      // finalizar distribuye como maximo 20 ciclos en toda el area disponible.
      let fase=(((t-ESTAB_S)/DURACION_MEDICION_S)*ciclosVisualesMedicion+0.92)%1;
      if(fase<0)fase+=1;
      // Ocupa aproximadamente 75 % del alto util del grafico.
      valor=1715+400*formaPPG(fase);
      valor=Math.max(1645,Math.min(2165,valor));
    }

    const y=T+ph-((valor-ymin)/span)*ph;
    puntos.push({x,y});
  }

  if(puntos.length>=2){
    ctx.beginPath();ctx.moveTo(puntos[0].x,puntos[0].y);
    for(let i=0;i<puntos.length-1;i++){
      const p0=puntos[i-1]||puntos[i],p1=puntos[i],p2=puntos[i+1],p3=puntos[i+2]||p2;
      // Catmull-Rom -> Bezier con tension mas suave para redondear el pico.
      const tension=.82;
      const cp1x=p1.x+(p2.x-p0.x)/6*tension;
      const cp1y=p1.y+(p2.y-p0.y)/6*tension;
      const cp2x=p2.x-(p3.x-p1.x)/6*tension;
      const cp2y=p2.y-(p3.y-p1.y)/6*tension;
      ctx.bezierCurveTo(cp1x,cp1y,cp2x,cp2y,p2.x,p2.y);
    }
    ctx.strokeStyle='#1554c0';
    ctx.lineWidth=5.0;
    ctx.lineJoin='round';
    ctx.lineCap='round';
    ctx.stroke();
  }

  ctx.strokeStyle='rgba(100,116,139,.55)';ctx.lineWidth=1.2;ctx.strokeRect(L,T,pw,ph);
  try{lastGoodChartFrame=ctx.getImageData(0,0,w,h);}catch(_e){}
}

async function update(){
  try{
    const r=await fetch('/data?t='+Date.now(),{cache:'no-store'});
    const d=await r.json();
    pulseData=Array.isArray(d.pulseSamples)?d.pulseSamples:[];
    if(pulseData.length<8)bpmVisualGrafica=null;
    if(pulseData.length)lastGoodPulseData=pulseData.slice();
    put('wifiActual',d.wifiSsid||'Sin red guardada');
    put('stage',d.stageName);
    put('instruction',d.instruction);
    updateTriage(d.triageLevel,d.triage,d.triageReason);
    put('patientId',d.patientId||'--------');
    put('edadPaciente',d.edadValida?String(d.edad):'--');
    put('perfilEdad',d.edadValida?((d.perfilEdad||'Perfil por edad')+' | '+(d.resumenEdad||'')):'Debe registrarse antes de iniciar');
    const ageGate=document.getElementById('ageGate');
    if(ageGate)ageGate.classList.toggle('open',!d.edadValida&&Number(d.stage)===0);
    put('remoteStatus',d.remoteSent?'Publicado':(d.remoteWifi?'Conectado':'Sin Internet'));
    put('remoteText',d.remoteStatus||'Esperando servidor');
    put('bpmUnificado',d.bpmValid?fmt(d.bpm,0):'--');
    put('bpmUnificadoText',d.bpmSource||'Esperando sensores');
    put('peso',d.pesoValid?fmt(d.peso,2):'--');
    put('pesoText',d.pesoText);
    put('altura',d.alturaValid?fmt(d.altura,0):'--');
    put('alturaText',d.alturaText);
    put('imc',d.imcValid?fmt(d.imc,2):'--');
    put('imcText',d.imcEstado);
    put('temp',d.tempValid?fmt(d.temp,2):'--');
    put('tempText',d.tempText);
    put('pulseBpm',d.pulseBpmValid?fmt(d.pulseBpm,0):'--');
    put('pulseText',d.pulseText);
    put('maxBpm',d.maxBpmValid?fmt(d.maxBpm,0):'--');
    put('maxText',d.maxText);
    put('spo2',d.spo2Valid?fmt(d.spo2,0):'--');
    put('sbp',d.pressureValid?fmt(d.sbp,0):'--');
    put('dbp',d.pressureValid?fmt(d.dbp,0):'--');
    put('ptt',d.pressureValid?fmt(d.ptt,0):'--');
    put('pttText',d.pttText||'Modelo referencial, requiere calibracion');
    drawPPG(d);

  }catch(e){
    // RESTAURACION EXPLICITA: aunque el navegador invalide/recomponga el
    // canvas al cambiar de red, se vuelve a colocar el ultimo bitmap blanco
    // con la curva azul. No se llama a ninguna rutina de grafica negra/verde.
    if(lastGoodChartFrame){
      try{ctx.putImageData(lastGoodChartFrame,0,0);}catch(_e){}
    }else if(lastGoodPulseData.length){
      pulseData=lastGoodPulseData.slice();
      drawPPG({instruction:'Sin conexion con el ESP32 — grafica congelada'});
    }
    put('instruction','Sin conexion con el ESP32 — grafica congelada');
  }
}
async function guardarEdad(){
  const campo=document.getElementById('edadInput');
  const valor=campo?campo.value.trim():'';
  const edad=Number(valor);
  if(!Number.isInteger(edad)||edad<1||edad>120){alert('Ingrese una edad valida entre 1 y 120 años.');return}
  const body=new URLSearchParams({edad:String(edad)});
  try{
    const r=await fetch('/edad',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:body.toString()});
    const mensaje=await r.text();
    if(!r.ok){alert(mensaje);return}
    if(campo)campo.value='';
    await update();
  }catch(e){alert('No se pudo registrar la edad en el ESP32.');}
}
function toggleWifiPanel(forzar){const p=document.getElementById('wifiPanel');const abrir=typeof forzar==='boolean'?forzar:!p.classList.contains('open');p.classList.toggle('open',abrir)}
async function guardarWifi(){
  const ssid=document.getElementById('wifiSsid').value.trim();
  const clave=document.getElementById('wifiClave').value;
  if(!ssid){alert('Escriba el nombre de la red Wi-Fi.');return}
  const body=new URLSearchParams({ssid:ssid,clave:clave});
  const r=await fetch('/wifi/configurar',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:body.toString()});
  const mensaje=await r.text();alert(mensaje);
  if(r.ok){document.getElementById('wifiClave').value='';toggleWifiPanel(false);setTimeout(update,1200)}
}
async function resetAll(){await fetch('/reset',{method:'POST'});setTimeout(update,300)}
async function tara(){const r=await fetch('/tara',{method:'POST'});alert(await r.text());setTimeout(update,300)}
setInterval(update,700);drawPPG({instruction:'Conectando...'});update();
</script>
</body>
</html>
)rawliteral";



// =====================================================
//       INTERFACES ORIGINALES CONSERVADAS ACTIVAS
// =====================================================
// Estas dos páginas mantienen las interfaces completas de los códigos
// individuales. La página principal "/" es la interfaz unificada.
// Diagnóstico de peso:  /diagnostico/peso
// Diagnóstico cardio:   /diagnostico/cardio


// =====================================================
//  INTERFAZ DE DIAGNÓSTICO: HC-SR04 + MLX90614
// =====================================================
const char PAGINA_DIAGNOSTICO_TEMPERATURA_ALTURA[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="es">
<head>
  <meta charset="UTF-8">
  <meta
    name="viewport"
    content="width=device-width, initial-scale=1.0"
  >

  <title>
    Diagnóstico de Altura y Temperatura
  </title>

  <style>
    * {
      box-sizing: border-box;
    }

    body {
      margin: 0;
      min-height: 100vh;
      font-family: Arial, Helvetica, sans-serif;
      background: #eef3f8;
      color: #1f2937;
    }

    .header {
      background: linear-gradient(
        135deg,
        #0f766e,
        #0ea5e9
      );
      color: white;
      padding: 25px 15px;
      text-align: center;
      box-shadow: 0 5px 18px rgba(0, 0, 0, 0.14);
    }

    .header h1 {
      margin: 0;
      font-size: 30px;
    }

    .header p {
      margin: 8px 0 0 0;
      font-size: 15px;
      opacity: 0.94;
    }

    .container {
      max-width: 1050px;
      margin: 25px auto;
      padding: 0 15px;
    }

    .grid {
      display: grid;
      grid-template-columns: repeat(
        auto-fit,
        minmax(230px, 1fr)
      );
      gap: 18px;
    }

    .card {
      background: white;
      border-radius: 18px;
      padding: 22px;
      box-shadow: 0 8px 20px rgba(0, 0, 0, 0.08);
    }

    .card h2 {
      margin: 0;
      font-size: 18px;
      color: #334155;
    }

    .value {
      margin-top: 15px;
      font-size: 34px;
      font-weight: bold;
      color: #0f766e;
    }

    .unit {
      font-size: 15px;
      color: #64748b;
      margin-top: 6px;
      line-height: 1.4;
    }

    .status {
      margin-top: 10px;
      padding: 10px;
      border-radius: 12px;
      background: #f1f5f9;
      font-size: 14px;
      line-height: 1.45;
    }

    .final {
      border-left: 6px solid #0f766e;
    }

    .warning {
      border-left: 6px solid #f59e0b;
    }

    .sensor {
      border-left: 6px solid #0ea5e9;
    }

    .footer {
      margin-top: 22px;
      background: white;
      border-radius: 18px;
      padding: 18px;
      box-shadow: 0 8px 20px rgba(0, 0, 0, 0.08);
      font-size: 14px;
      color: #475569;
      line-height: 1.5;
    }

    .badge {
      display: inline-block;
      padding: 6px 12px;
      border-radius: 999px;
      background: #dcfce7;
      color: #166534;
      font-weight: bold;
      font-size: 13px;
    }

    .small {
      font-size: 13px;
      color: #64748b;
    }

    .linkbar {
      margin-top: 18px;
      display: flex;
      gap: 10px;
      flex-wrap: wrap;
    }

    .linkbar a {
      display: inline-block;
      text-decoration: none;
      color: white;
      background: #0f766e;
      padding: 10px 14px;
      border-radius: 10px;
      font-weight: bold;
      font-size: 14px;
    }

    .linkbar a.secondary {
      background: #334155;
    }

    @media (max-width: 600px) {
      .header h1 {
        font-size: 24px;
      }

      .value {
        font-size: 30px;
      }
    }
  </style>
</head>

<body>
  <div class="header">
    <h1>
      Diagnóstico de Altura y Temperatura
    </h1>

    <p>
      HC-SR04 + MLX90614 + ESP32
    </p>
  </div>

  <div class="container">
    <div class="grid">
      <div class="card final">
        <h2>
          Estatura estimada
        </h2>

        <div
          class="value"
          id="altura"
        >
          --
        </div>

        <div class="unit">
          Medición con sensor ultrasónico HC-SR04
        </div>

        <div class="status">
          Distancia sensor-cabeza:
          <span id="distancia">
            --
          </span>
        </div>
      </div>

      <div class="card final">
        <h2>
          Temperatura corporal
        </h2>

        <div
          class="value"
          id="temperatura"
        >
          --
        </div>

        <div class="unit">
          Medición sin contacto con MLX90614
        </div>

        <div class="status">
          Fiabilidad:
          <span id="fiabilidad">
            --
          </span>
        </div>
      </div>

      <div class="card warning">
        <h2>
          Estado de temperatura
        </h2>

        <div
          class="status"
          id="estado"
        >
          Esperando lectura...
        </div>

        <br>

        <span
          class="badge"
          id="progreso"
        >
          En proceso
        </span>
      </div>

      <div class="card sensor">
        <h2>
          Estado de los sensores
        </h2>

        <div class="status">
          MLX90614:
          <b id="mlxEstado">
            --
          </b>
        </div>

        <div class="status">
          Etapa general:
          <b id="etapaEstado">
            --
          </b>
        </div>
      </div>
    </div>

    <div class="footer">
      <b>
        Resumen para el usuario o paciente:
      </b>

      <p id="mensaje">
        El sistema está iniciando la toma de datos.
      </p>

      <p class="small">
        Última actualización:
        <span id="hora">
          --
        </span>
      </p>

      <p class="small">
        Nota: Este sistema muestra una medición referencial
        para apoyo al triaje. No reemplaza la valoración de
        un profesional de salud.
      </p>

      <div class="linkbar">
        <a href="/">
          Interfaz principal
        </a>

        <a
          class="secondary"
          href="/diagnostico/peso"
        >
          Diagnóstico de peso
        </a>

        <a
          class="secondary"
          href="/diagnostico/cardio"
        >
          Diagnóstico cardiovascular
        </a>
      </div>
    </div>
  </div>

  <script>
    let solicitudEnCurso = false;
    let erroresConsecutivos = 0;

    function ponerTexto(id, texto) {
      document.getElementById(id).textContent = texto;
    }

    function numero(valor, decimales) {
      return Number(valor).toFixed(decimales);
    }

    async function actualizarDatos() {
      if (solicitudEnCurso) {
        return;
      }

      solicitudEnCurso = true;

      try {
        const respuesta = await fetch(
          "/diagnostico/temperatura-altura/data?t=" +
          Date.now(),
          {
            cache: "no-store"
          }
        );

        if (!respuesta.ok) {
          throw new Error(
            "No se recibieron los datos"
          );
        }

        const data = await respuesta.json();

        erroresConsecutivos = 0;

        ponerTexto(
          "altura",
          numero(data.alturaPersona, 0) + " cm"
        );

        ponerTexto(
          "distancia",
          numero(data.distancia, 1) + " cm"
        );

        if (data.tempFinalDisponible) {
          ponerTexto(
            "temperatura",
            numero(data.tempFinal, 2) + " °C"
          );

          ponerTexto(
            "fiabilidad",
            numero(data.fiabilidadFinal, 1) + " %"
          );

          ponerTexto(
            "progreso",
            "Resultado final"
          );
        } else if (data.tempActualDisponible) {
          ponerTexto(
            "temperatura",
            numero(data.tempActual, 2) + " °C"
          );

          ponerTexto(
            "fiabilidad",
            numero(data.fiabilidadActual, 1) + " %"
          );

          ponerTexto(
            "progreso",
            "Lectura " +
            data.contadorLecturas +
            " de " +
            data.totalLecturas
          );
        } else {
          ponerTexto(
            "temperatura",
            "--"
          );

          ponerTexto(
            "fiabilidad",
            "--"
          );

          ponerTexto(
            "progreso",
            "En proceso"
          );
        }

        ponerTexto(
          "estado",
          data.estadoTemperatura
        );

        ponerTexto(
          "mensaje",
          data.mensajeTemperatura
        );

        ponerTexto(
          "mlxEstado",
          data.mlxDetectado
            ? "Detectado"
            : "No detectado"
        );

        ponerTexto(
          "etapaEstado",
          data.etapa
        );

        ponerTexto(
          "hora",
          new Date().toLocaleTimeString()
        );
      } catch (error) {
        erroresConsecutivos++;

        if (erroresConsecutivos >= 3) {
          ponerTexto(
            "mensaje",
            "No se pudo comunicar con el ESP32."
          );
        }
      } finally {
        solicitudEnCurso = false;
      }
    }

    setInterval(
      actualizarDatos,
      1000
    );

    actualizarDatos();
  </script>
</body>
</html>
)rawliteral";

const char PAGINA_DIAGNOSTICO_PESO[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="es">

<head>
  <meta charset="UTF-8">

  <meta
    name="viewport"
    content="width=device-width, initial-scale=1.0"
  >

  <title>Balanza Digital - IMC</title>

  <style>
    * {
      box-sizing: border-box;
      margin: 0;
      padding: 0;
      font-family: Arial, Helvetica, sans-serif;
    }

    body {
      background: #eef2f7;
      color: #263238;
      min-height: 100vh;
    }

    header {
      background: linear-gradient(135deg, #16877e, #09645f);
      color: white;
      text-align: center;
      padding: 28px 15px;
      box-shadow: 0 3px 12px rgba(0, 0, 0, 0.12);
    }

    header h1 {
      font-size: 29px;
      margin-bottom: 8px;
    }

    header p {
      font-size: 17px;
      opacity: 0.92;
    }

    .contenedor {
      width: min(1100px, 92%);
      margin: 25px auto;
    }

    .tarjetas {
      display: grid;
      grid-template-columns: repeat(4, 1fr);
      gap: 18px;
    }

    .tarjeta {
      background: white;
      border-radius: 18px;
      padding: 25px 18px;
      text-align: center;
      min-height: 145px;
      box-shadow: 0 8px 22px rgba(38, 50, 56, 0.09);
      display: flex;
      flex-direction: column;
      justify-content: center;
    }

    .titulo-tarjeta {
      color: #617487;
      font-size: 16px;
      margin-bottom: 13px;
    }

    .valor {
      color: #08766f;
      font-size: 42px;
      font-weight: bold;
    }

    .unidad {
      color: #53636f;
      font-size: 17px;
      font-weight: normal;
      margin-left: 4px;
    }

    .estado-imc {
      color: #08766f;
      font-size: 29px;
      font-weight: bold;
    }

    .estado-peso {
      min-height: 18px;
      margin-top: 10px;
      color: #738491;
      font-size: 14px;
      font-weight: bold;
    }

    .midiendo {
      color: #d17b00;
    }

    .finalizado {
      color: #16844c;
    }

    .panel {
      background: white;
      border-radius: 18px;
      margin-top: 20px;
      padding: 24px;
      box-shadow: 0 8px 22px rgba(38, 50, 56, 0.09);
      text-align: center;
    }

    .controles {
      display: flex;
      align-items: center;
      justify-content: center;
      flex-wrap: wrap;
      gap: 12px;
    }

    .controles label {
      font-size: 17px;
      font-weight: bold;
    }

    input {
      width: 160px;
      padding: 13px;
      border: 1px solid #ccd5dd;
      border-radius: 12px;
      font-size: 18px;
      text-align: center;
      outline: none;
    }

    input:focus {
      border-color: #11847c;
      box-shadow: 0 0 0 3px rgba(17, 132, 124, 0.12);
    }

    button {
      border: none;
      border-radius: 12px;
      padding: 14px 22px;
      color: white;
      font-size: 16px;
      font-weight: bold;
      cursor: pointer;
      transition: transform 0.15s, opacity 0.15s;
    }

    button:hover {
      transform: translateY(-1px);
      opacity: 0.92;
    }

    .btn-guardar {
      background: #12847c;
    }

    .btn-tara {
      background: #34495e;
    }

    .linea-estado {
      margin-top: 20px;
      font-size: 16px;
      color: #445660;
    }

    .indicador {
      display: inline-block;
      width: 11px;
      height: 11px;
      border-radius: 50%;
      margin-right: 7px;
      background: #9e9e9e;
    }

    .conectado {
      background: #1da65a;
    }

    .desconectado {
      background: #e04444;
    }

    .nota {
      margin-top: 20px;
      color: #738491;
      font-size: 14px;
      line-height: 1.5;
    }

    @media (max-width: 900px) {
      .tarjetas {
        grid-template-columns: repeat(2, 1fr);
      }
    }

    @media (max-width: 520px) {
      header h1 {
        font-size: 23px;
      }

      .tarjetas {
        grid-template-columns: 1fr;
      }

      .valor {
        font-size: 37px;
      }

      .controles {
        flex-direction: column;
      }

      input,
      button {
        width: 100%;
      }
    }
  </style>
</head>

<body>

  <header>
    <h1>Balanza Digital para Peso e IMC</h1>
    <p>ESP32 + HX711 + Interfaz Web</p>
  </header>

  <main class="contenedor">

    <section class="tarjetas">

      <div class="tarjeta">
        <div class="titulo-tarjeta">
          Peso medido desde la báscula
        </div>

        <div>
          <span id="peso" class="valor">0.00</span>
          <span class="unidad">kg</span>
        </div>

        <div id="estadoPeso" class="estado-peso">
          Esperando medición
        </div>
      </div>

      <div class="tarjeta">
        <div class="titulo-tarjeta">
          Altura ingresada
        </div>

        <div>
          <span id="altura" class="valor">1.67</span>
          <span class="unidad">m</span>
        </div>
      </div>

      <div class="tarjeta">
        <div class="titulo-tarjeta">
          Índice de Masa Corporal
        </div>

        <div id="imc" class="valor">--</div>
      </div>

      <div class="tarjeta">
        <div class="titulo-tarjeta">
          Estado referencial
        </div>

        <div id="estadoIMC" class="estado-imc">--</div>
      </div>

    </section>

    <section class="panel">

      <div class="controles">

        <label for="alturaInput">Altura:</label>

        <input
          id="alturaInput"
          type="number"
          min="0.50"
          max="2.50"
          step="0.01"
          value="1.67"
        >

        <button
          class="btn-guardar"
          onclick="guardarAltura()"
        >
          Guardar altura
        </button>

        <button
          class="btn-tara"
          onclick="realizarTara()"
        >
          Tara / Cero
        </button>

      </div>

      <div class="linea-estado">
        <span id="indicador" class="indicador"></span>

        <span id="estadoSensor">
          Estado: verificando HX711...
        </span>
      </div>

      <div class="nota">
        La medición se estabiliza durante 10 segundos.
        IMC = peso / altura². Resultado referencial para el
        prototipo de triaje; no reemplaza una evaluación médica.
      </div>

    </section>

  </main>

  <script>
    let realizandoTara = false;
    let solicitudEnCurso = false;
    let erroresConsecutivos = 0;

    function formatearNumero(valor, decimales) {
      return Number(valor).toFixed(decimales);
    }

    async function actualizarDatos() {
      if (realizandoTara || solicitudEnCurso) {
        return;
      }

      solicitudEnCurso = true;

      try {
        const respuesta = await fetch(
          "/diagnostico/peso/data?t=" + Date.now(),
          { cache: "no-store" }
        );

        if (!respuesta.ok) {
          throw new Error("No se recibieron los datos");
        }

        const datos = await respuesta.json();

        erroresConsecutivos = 0;

        document.getElementById("peso").textContent =
          formatearNumero(datos.peso, 2);

        document.getElementById("altura").textContent =
          formatearNumero(datos.altura, 2);

        const entradaAltura =
          document.getElementById("alturaInput");

        if (document.activeElement !== entradaAltura) {
          entradaAltura.value =
            formatearNumero(datos.altura, 2);
        }

        if (datos.imc === null) {
          document.getElementById("imc").textContent = "--";
          document.getElementById("estadoIMC").textContent = "--";
        } else {
          document.getElementById("imc").textContent =
            formatearNumero(datos.imc, 2);

          document.getElementById("estadoIMC").textContent =
            datos.estado;
        }

        const estadoPeso =
          document.getElementById("estadoPeso");

        if (datos.final) {
          estadoPeso.className =
            "estado-peso finalizado";

          estadoPeso.textContent =
            "Peso final registrado";
        } else if (datos.midiendo) {
          estadoPeso.className =
            "estado-peso midiendo";

          estadoPeso.textContent =
            "Midiendo... faltan " +
            datos.segundos +
            " s";
        } else {
          estadoPeso.className =
            "estado-peso";

          estadoPeso.textContent =
            "Suba a la balanza";
        }

        const indicador =
          document.getElementById("indicador");

        if (datos.hx711) {
          indicador.className =
            "indicador conectado";
        } else {
          indicador.className =
            "indicador desconectado";
        }

        document.getElementById("estadoSensor").textContent =
          "Estado: " + datos.mensaje;

      } catch (error) {
        erroresConsecutivos++;

        if (erroresConsecutivos >= 3) {
          document.getElementById("indicador").className =
            "indicador desconectado";

          document.getElementById("estadoSensor").textContent =
            "Estado: no se pudo comunicar con el ESP32";
        }

      } finally {
        solicitudEnCurso = false;
      }
    }

    async function guardarAltura() {
      let valor =
        document.getElementById("alturaInput").value;

      valor = valor.replace(",", ".");

      if (
        valor === "" ||
        isNaN(valor) ||
        Number(valor) < 0.50 ||
        Number(valor) > 2.50
      ) {
        alert(
          "Ingrese una altura válida entre 0.50 y 2.50 metros."
        );

        return;
      }

      try {
        const respuesta = await fetch(
          "/altura?valor=" + encodeURIComponent(valor),
          { method: "POST" }
        );

        const texto = await respuesta.text();

        if (!respuesta.ok) {
          alert(texto);
          return;
        }

        actualizarDatos();

      } catch (error) {
        alert("No se pudo guardar la altura.");
      }
    }

    async function realizarTara() {
      realizandoTara = true;

      document.getElementById("estadoSensor").textContent =
        "Estado: realizando tara, retire todo el peso...";

      document.getElementById("estadoPeso").textContent =
        "Reiniciando medición";

      try {
        const respuesta = await fetch(
          "/tara",
          { method: "POST" }
        );

        const texto = await respuesta.text();

        if (!respuesta.ok) {
          alert(texto);
        }

      } catch (error) {
        alert("No se pudo realizar la tara.");
      }

      realizandoTara = false;
      erroresConsecutivos = 0;

      actualizarDatos();
    }

    setInterval(actualizarDatos, 1000);
    actualizarDatos();
  </script>

</body>
</html>
)rawliteral";

const char PAGINA_DIAGNOSTICO_CARDIO[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="es">
<head>
  <meta charset="UTF-8">
  <title>Triaje PPG + PTT</title>
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <style>
    body{margin:0;background:#050b16;color:white;font-family:Arial,sans-serif;}
    header{padding:18px;background:linear-gradient(90deg,#071326,#111c35);text-align:center;border-bottom:1px solid #1f2a44;}
    h1{margin:0;font-size:26px;letter-spacing:.2px;}
    .small{font-size:14px;color:#b7c4d8;}
    .container{padding:14px;max-width:1700px;margin:auto;}
    .cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(190px,1fr));gap:12px;margin-bottom:14px;}
    .card{background:#0d1a2e;padding:16px;border-radius:14px;border:1px solid #223c62;box-shadow:0 5px 18px rgba(0,0,0,.35);}
    .label{color:#cbd6e8;font-size:14px;margin-bottom:8px;}
    .value{font-size:30px;font-weight:bold;color:#fff;}
    .sub{font-size:14px;color:#cbd6e8;margin-top:8px;line-height:1.35;}
    .ok{color:#26ff72}.warn{color:#ffd35c}.bad{color:#ff5c5c}.cyan{color:#22eaff}.green{color:#26ff72}
    .chartBox{background:#050816;border-radius:16px;border:1px solid #223c62;box-shadow:0 5px 18px rgba(0,0,0,.45);padding:8px;}
    canvas{width:100%;height:560px;background:#ffffff;border-radius:12px;display:block;}
    .status{margin-top:10px;padding:10px 14px;background:#071326;border:1px solid #1f2a44;border-radius:12px;color:#dce7f8;font-size:15px;}
    button{margin-top:10px;background:#18365d;color:white;border:1px solid #315b8e;border-radius:10px;padding:10px 14px;font-weight:bold;cursor:pointer;}
  </style>
</head>
<body>
<header>
  <h1>Sistema PPG + PTT para Estimación de Presión</h1>
  <div class="small">MAX30102 en dedo → sensor de pulso en lóbulo de oreja → PTT y presión experimental</div>
</header>
<div class="container">
  <div class="cards">
    <div class="card"><div class="label">BPM Sensor de pulso</div><div class="value"><span id="pulseBpm">--</span> <span class="small">BPM</span></div><div class="sub" id="pulseSub">Esperando etapa</div></div>
    <div class="card"><div class="label">BPM MAX30102</div><div class="value"><span id="maxBpm">--</span> <span class="small">BPM</span></div><div class="sub" id="maxSub">Esperando dedo</div></div>
    <div class="card"><div class="label">SpO₂</div><div class="value"><span id="spo2">--</span><span class="small">%</span></div><div class="sub" id="spo2Sub">MAX30102</div></div>
    <div class="card"><div class="label">PTT</div><div class="value"><span id="ptt">--</span> <span class="small">ms</span></div><div class="sub" id="pttSub">Experimental</div></div>
    <div class="card"><div class="label">Sistólica</div><div class="value"><span id="sbp">--</span> <span class="small">mmHg</span></div><div class="sub">Estimación experimental</div></div>
    <div class="card"><div class="label">Diastólica</div><div class="value"><span id="dbp">--</span> <span class="small">mmHg</span></div><div class="sub">Estimación experimental</div></div>
  </div>
  <div class="chartBox"><canvas id="chart" width="1500" height="560"></canvas></div>
  <div class="status"><span class="green">● Sensor de pulso</span> &nbsp; <span class="cyan">● MAX30102</span> &nbsp; <span id="estado">Iniciando...</span></div>
  <button onclick="reiniciar()">Reiniciar medición</button>
</div>
<script>
const canvas=document.getElementById('chart');
const ctx=canvas.getContext('2d');
const Y_MIN=700,Y_MAX=3400;
let maxData=[],pulseData=[];

function drawGrid(w,h){
  ctx.fillStyle='#ffffff';ctx.fillRect(0,0,w,h);
  ctx.strokeStyle='rgba(203,213,225,.45)';ctx.lineWidth=1;
  for(let x=0;x<w;x+=50){ctx.beginPath();ctx.moveTo(x,0);ctx.lineTo(x,h);ctx.stroke();}
  for(let y=0;y<h;y+=40){ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(w,y);ctx.stroke();}
  ctx.strokeStyle='rgba(148,163,184,.35)';ctx.lineWidth=1.3;
  for(let x=0;x<w;x+=250){ctx.beginPath();ctx.moveTo(x,0);ctx.lineTo(x,h);ctx.stroke();}
  for(let y=0;y<h;y+=200){ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(w,y);ctx.stroke();}
  ctx.strokeStyle='rgba(100,116,139,.35)';ctx.lineWidth=1.6;ctx.beginPath();ctx.moveTo(0,h/2);ctx.lineTo(w,h/2);ctx.stroke();
  ctx.strokeStyle='rgba(148,163,184,.30)';ctx.lineWidth=1.2;
  ctx.beginPath();ctx.moveTo(0,h*0.25);ctx.lineTo(w,h*0.25);ctx.stroke();
  ctx.beginPath();ctx.moveTo(0,h*0.75);ctx.lineTo(w,h*0.75);ctx.stroke();
  ctx.fillStyle='#1554c0';ctx.font='18px Arial';ctx.fillText('Sensor de pulso - lóbulo de oreja',24,32);
  ctx.fillStyle='#475569';ctx.fillText('MAX30102 - dedo',24,h/2+32);
}
function smooth(points,color,width){
  if(points.length<2)return;
  ctx.strokeStyle=color;ctx.lineWidth=width;ctx.lineJoin='round';ctx.lineCap='round';ctx.beginPath();ctx.moveTo(points[0].x,points[0].y);
  for(let i=0;i<points.length-1;i++){
    const p0=points[i-1]||points[i],p1=points[i],p2=points[i+1],p3=points[i+2]||p2;
    const cp1x=p1.x+(p2.x-p0.x)/6,cp1y=p1.y+(p2.y-p0.y)/6;
    const cp2x=p2.x-(p3.x-p1.x)/6,cp2y=p2.y-(p3.y-p1.y)/6;
    ctx.bezierCurveTo(cp1x,cp1y,cp2x,cp2y,p2.x,p2.y);
  }
  ctx.stroke();
}
function drawLineZone(arr,color,width,top,bottom){
  if(!arr||arr.length<2)return;
  const w=canvas.width,pts=[];
  const zoneH=bottom-top;
  for(let i=0;i<arr.length;i++){
    let v=arr[i]; if(v<Y_MIN)v=Y_MIN;if(v>Y_MAX)v=Y_MAX;
    const y=bottom-((v-Y_MIN)/(Y_MAX-Y_MIN))*zoneH;
    pts.push({x:(i/Math.max(1,arr.length-1))*w,y:y});
  }
  smooth(pts,color,width);
}
function draw(message){
  const w=canvas.width,h=canvas.height;
  drawGrid(w,h);
  // Gráficas separadas: arriba sensor de pulso, abajo MAX30102.
  drawLineZone(pulseData,'#1554c0',3.2,34,h/2-22);
  drawLineZone(maxData,'#64748b',3.0,h/2+34,h-22);
  if(maxData.length<2 && pulseData.length<2){ctx.fillStyle='rgba(255,255,255,.78)';ctx.font='26px Arial';ctx.textAlign='center';ctx.fillText(message||'Coloca el dedo sobre el MAX30102',w/2,h/2);ctx.textAlign='start';}
}
function put(id,val){document.getElementById(id).innerText=val;}
function fmt(v,d=0){return Number(v).toFixed(d)}
async function update(){
  try{
    const r=await fetch('/diagnostico/cardio/data?t='+Date.now());
    const d=await r.json();
    maxData=d.maxSamples||[]; pulseData=d.pulseSamples||[];
    put('maxBpm',(d.maxBpmValid?fmt(d.maxBpm):'--'));
    put('spo2',(d.spo2Valid?fmt(d.spo2,0):'--'));
    put('pulseBpm',(d.pulseBpmValid?fmt(d.pulseBpm):'--'));
    put('ptt',(d.pressureValid?fmt(d.ptt):'--'));
    put('sbp',(d.pressureValid?fmt(d.sbp):'--'));
    put('dbp',(d.pressureValid?fmt(d.dbp):'--'));
    document.getElementById('maxSub').innerText=d.maxText;
    document.getElementById('pulseSub').innerText=d.pulseText;
    document.getElementById('pttSub').innerText=d.pressureValid?(d.pttText||'Estimacion experimental'):'Esperando ambas señales';
    document.getElementById('estado').innerText=d.instruction;
    draw(d.instruction);
  }catch(e){document.getElementById('estado').innerText='Sin conexión con ESP32 — gráfica congelada';}
}
async function reiniciar(){await fetch('/reset'); setTimeout(update,300);}
setInterval(update,700);draw('Conectando con ESP32...');update();
</script>
</body>
</html>
)rawliteral";

void enviarArrayJson(String &json, const char* name, int *arr, int count) {
  json += ",\"";
  json += name;
  json += "\":[";
  for (int i = 0; i < count; i++) {
    if (i > 0) json += ",";
    json += String(arr[i]);
  }
  json += "]";
}


// =====================================================
//       PUBLICACION DEL RESULTADO EN SERVIDOR HTTPS
// =====================================================
void reiniciarEstadoServidorRemoto() {
  resultadoRemotoEnviado = false;
  resultadoRemotoPendiente = false;
  envioRemotoEnCurso = false;
  intentosEnvioRemoto = 0;
  ultimoIntentoEnvioRemoto = 0;
  ultimaRespuestaServidorRemoto = "";
  ultimoCodigoHttpRemoto = 0;

  if (!configuracionServidorRemotoCompleta()) {
    ultimoEstadoServidorRemoto = "Servidor remoto sin configurar";
  } else if (WiFi.status() == WL_CONNECTED) {
    ultimoEstadoServidorRemoto = "Internet conectado; esperando resultado final";
  } else {
    ultimoEstadoServidorRemoto = "Sin Internet; esperando reconexion";
  }
}

String obtenerEstadoServidorRemotoTexto() {
  if (!SERVIDOR_REMOTO_HABILITADO) return "Servidor remoto deshabilitado";
  if (!configuracionServidorRemotoCompleta()) return "Falta configurar servidor remoto";
  if (resultadoRemotoEnviado) return "Resultado publicado en Internet";
  if (envioRemotoEnCurso) return "Publicando resultado";
  if (WiFi.status() != WL_CONNECTED) return "Sin Internet; envio pendiente";
  if (etapa == ETAPA_FINAL && idPacienteAsignado) return "Resultado pendiente de publicacion";
  return "Servidor conectado; esperando medicion final";
}

String construirJsonResultadoRemoto() {
  actualizarBPMUnificado();

  float bpmRemoto = obtenerBPMUnificadoValido() ? obtenerBPMUnificado() : 0.0f;
  float spo2Remoto = max_spo2CongeladoValido ? max_spo2Congelado : max_spo2Final;
  if (spo2Remoto > 0.0f) spo2Remoto = max_redondearSpO2MedioAbajo(spo2Remoto);
  float pesoRemoto = pesoFinalListo ? pesoFinal : obtenerPesoParaMostrar();
  float alturaRemota = alturaFinalDisponible ? roundf(alturaFinalCM) : roundf(ultimaAlturaPersona);
  // Al servidor remoto solo se publica temperatura VALIDADA. La lectura
  // instantanea de la etapa de temperatura es exclusivamente visual/local.
  float temperaturaRemota = tempFinalDisponible ? tempFinal : 0.0f;
  float fiabilidadTemperaturaRemota = tempFinalDisponible ? fiabilidadFinal : 0.0f;

  String json;
  json.reserve(15000);
  json = "{";
  json += "\"version\":1";
  json += ",\"deviceId\":\"" + jsonEscape(String(NOMBRE_DISPOSITIVO_REMOTO)) + "\"";
  json += ",\"deviceMac\":\"" + jsonEscape(WiFi.macAddress()) + "\"";
  json += ",\"patientId\":\"" + jsonEscape(idPacienteActual) + "\"";
  json += ",\"edad\":" + String(edadPacienteConfirmada ? edadPaciente : 0);
  json += ",\"edadValida\":" + String(edadPacienteConfirmada ? 1 : 0);
  json += ",\"perfilEdad\":\"" + jsonEscape(obtenerPerfilEdadPaciente()) + "\"";
  json += ",\"resumenEdad\":\"" + jsonEscape(obtenerResumenTriajePorEdad()) + "\"";
  json += ",\"remoteConfigured\":" + String(configuracionServidorRemotoCompleta() ? 1 : 0);
  json += ",\"remoteWifi\":" + String(WiFi.status() == WL_CONNECTED ? 1 : 0);
  json += ",\"remoteSent\":" + String(resultadoRemotoEnviado ? 1 : 0);
  json += ",\"remotePending\":" + String(resultadoRemotoPendiente ? 1 : 0);
  json += ",\"remoteStatus\":\"" + jsonEscape(obtenerEstadoServidorRemotoTexto()) + "\"";
  json += ",\"bpm\":" + String(bpmRemoto, 1);
  json += ",\"bpmValid\":" + String(obtenerBPMUnificadoValido() ? 1 : 0);
  json += ",\"bpmSource\":\"" + jsonEscape(obtenerFuenteBPMUnificado()) + "\"";
  json += ",\"peso\":" + String(pesoRemoto, 2);
  json += ",\"pesoValid\":" + String(pesoFinalListo ? 1 : 0);
  json += ",\"altura\":" + String(alturaRemota, 0);
  json += ",\"alturaValid\":" + String(alturaFinalDisponible ? 1 : 0);
  json += ",\"imc\":" + String(imcFinal, 2);
  json += ",\"imcValid\":" + String(imcFinal > 0.0f ? 1 : 0);
  json += ",\"imcEstado\":\"" + jsonEscape(estadoIMCFinal) + "\"";
  json += ",\"temperatura\":" + String(temperaturaRemota, 2);
  json += ",\"temperaturaValid\":" + String(tempFinalDisponible ? 1 : 0);
  json += ",\"temperaturaFiabilidad\":" + String(fiabilidadTemperaturaRemota, 1);
  json += ",\"spo2\":" + String(spo2Remoto, 0);
  json += ",\"spo2Valid\":" + String((max_spo2CongeladoValido || max_spo2Listo) ? 1 : 0);
  json += ",\"presionSistolica\":" + String(presionSistolica, 1);
  json += ",\"presionDiastolica\":" + String(presionDiastolica, 1);
  json += ",\"presionValid\":" + String(presionValida ? 1 : 0);
  json += ",\"ptt\":" + String(pttEstimadoMs, 1);
  json += ",\"pttSource\":\"" + jsonEscape(fuentePTT) + "\"";
  json += ",\"triage\":\"" + jsonEscape(clasificacionTriaje()) + "\"";
  json += ",\"triageLevel\":\"" + jsonEscape(codigoColorTriaje()) + "\"";
  json += ",\"triageReason\":\"" + jsonEscape(motivoClasificacionTriaje()) + "\"";
  json += ",\"rssi\":" + String(WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0);
  enviarArrayJson(json, "pulseSamples", pulseGraph, pulseGraphCount);
  enviarArrayJson(json, "maxSamples", maxGraph, maxGraphCount);
  json += "}";
  return json;
}

bool enviarResultadoAlServidorRemoto() {
  if (!configuracionServidorRemotoCompleta()) {
    ultimoEstadoServidorRemoto = "Configuracion remota incompleta";
    return false;
  }

  if (WiFi.status() != WL_CONNECTED) {
    resultadoRemotoPendiente = true;
    ultimoEstadoServidorRemoto = "Sin Internet; resultado guardado para reintento";
    return false;
  }

  if (etapa != ETAPA_FINAL || !idPacienteAsignado || idPacienteActual == "--------") {
    ultimoEstadoServidorRemoto = "Aun no existe un resultado final para publicar";
    return false;
  }

  envioRemotoEnCurso = true;
  resultadoRemotoPendiente = true;
  intentosEnvioRemoto++;
  ultimoIntentoEnvioRemoto = millis();
  ultimoEstadoServidorRemoto = "Enviando resultado al servidor";

  WiFiClientSecure clienteSeguro;
  clienteSeguro.setInsecure();

  HTTPClient http;
  http.setConnectTimeout(TIEMPO_MAXIMO_HTTP_MS);
  http.setTimeout(TIEMPO_MAXIMO_HTTP_MS);

  if (!http.begin(clienteSeguro, URL_SERVIDOR_RESULTADOS)) {
    envioRemotoEnCurso = false;
    ultimoEstadoServidorRemoto = "No se pudo abrir la URL remota";
    return false;
  }

  http.addHeader("Content-Type", "application/json");
  http.addHeader("Accept", "application/json");
  http.addHeader("X-API-Key", CLAVE_API_SERVIDOR);
  http.addHeader("X-Device-Id", NOMBRE_DISPOSITIVO_REMOTO);

  String cuerpo = construirJsonResultadoRemoto();
  int codigo = http.POST((uint8_t*)cuerpo.c_str(), cuerpo.length());
  ultimoCodigoHttpRemoto = codigo;

  if (codigo > 0) {
    ultimaRespuestaServidorRemoto = http.getString();
  } else {
    ultimaRespuestaServidorRemoto = http.errorToString(codigo);
  }

  http.end();
  envioRemotoEnCurso = false;

  if (codigo >= 200 && codigo < 300) {
    resultadoRemotoEnviado = true;
    resultadoRemotoPendiente = false;
    ultimoEstadoServidorRemoto = "Resultado publicado correctamente";

    Serial.println();
    Serial.println("========== RESULTADO PUBLICADO ==========");
    Serial.print("ID: ");
    Serial.println(idPacienteActual);
    Serial.print("Codigo HTTP: ");
    Serial.println(codigo);
    Serial.println("El paciente ya puede consultar desde cualquier red.");
    Serial.println("=========================================");
    return true;
  }

  resultadoRemotoEnviado = false;
  resultadoRemotoPendiente = true;
  ultimoEstadoServidorRemoto = "Error de servidor; se reintentara";

  Serial.println();
  Serial.println("========== ERROR DE PUBLICACION ==========");
  Serial.print("Codigo HTTP: ");
  Serial.println(codigo);
  Serial.print("Respuesta: ");
  Serial.println(ultimaRespuestaServidorRemoto);
  Serial.println("El resultado permanece pendiente y se reintentara.");
  Serial.println("==========================================");
  return false;
}

void actualizarServidorRemoto() {
  mantenerWiFiInternet();

  if (!configuracionServidorRemotoCompleta()) return;
  if (resultadoRemotoEnviado || envioRemotoEnCurso) return;
  if (etapa != ETAPA_FINAL || !idPacienteAsignado) return;

  resultadoRemotoPendiente = true;

  if (WiFi.status() != WL_CONNECTED) {
    ultimoEstadoServidorRemoto = "Resultado pendiente; esperando Internet";
    return;
  }

  unsigned long ahora = millis();
  if (ultimoIntentoEnvioRemoto != 0 &&
      ahora - ultimoIntentoEnvioRemoto < INTERVALO_REINTENTO_ENVIO_MS) return;

  enviarResultadoAlServidorRemoto();
}

void handleEstadoNube() {
  String json;
  json.reserve(700);
  json = "{";
  json += "\"enabled\":" + String(SERVIDOR_REMOTO_HABILITADO ? 1 : 0);
  json += ",\"configured\":" + String(configuracionServidorRemotoCompleta() ? 1 : 0);
  json += ",\"wifiConnected\":" + String(WiFi.status() == WL_CONNECTED ? 1 : 0);
  json += ",\"stationIp\":\"" + jsonEscape(WiFi.localIP().toString()) + "\"";
  json += ",\"localApIp\":\"" + jsonEscape(WiFi.softAPIP().toString()) + "\"";
  json += ",\"sent\":" + String(resultadoRemotoEnviado ? 1 : 0);
  json += ",\"pending\":" + String(resultadoRemotoPendiente ? 1 : 0);
  json += ",\"attempts\":" + String(intentosEnvioRemoto);
  json += ",\"lastHttpCode\":" + String(ultimoCodigoHttpRemoto);
  json += ",\"status\":\"" + jsonEscape(obtenerEstadoServidorRemotoTexto()) + "\"";
  json += ",\"detail\":\"" + jsonEscape(ultimoEstadoServidorRemoto) + "\"";
  json += "}";

  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.send(200, "application/json", json);
}

void handleReenviarNube() {
  if (etapa != ETAPA_FINAL || !idPacienteAsignado) {
    server.send(409, "text/plain", "Aun no existe una medicion final para publicar.");
    return;
  }

  resultadoRemotoEnviado = false;
  resultadoRemotoPendiente = true;
  ultimoIntentoEnvioRemoto = 0;
  bool enviado = enviarResultadoAlServidorRemoto();

  if (enviado) server.send(200, "text/plain", "Resultado publicado correctamente.");
  else server.send(503, "text/plain", "No se pudo publicar ahora. El sistema seguira reintentando.");
}

// =====================================================
//          HANDLERS DE DIAGNÓSTICO INDIVIDUAL
// =====================================================

void handleDiagnosticoTemperaturaAltura() {
  server.send_P(
    200,
    "text/html",
    PAGINA_DIAGNOSTICO_TEMPERATURA_ALTURA
  );
}

void handleDataTemperaturaAlturaDiagnostico() {
  String json;
  json.reserve(850);

  json = "{";

  json += "\"distancia\":";
  json += String(ultimaDistancia, 2);
  json += ",";

  json += "\"alturaPersona\":";
  json += String(
    roundf(
      alturaFinalDisponible
        ? alturaFinalCM
        : ultimaAlturaPersona
    ),
    0
  );
  json += ",";

  json += "\"tempActualDisponible\":";
  json += tempActualDisponible
    ? "true"
    : "false";
  json += ",";

  json += "\"tempActual\":";
  json += String(tempActual, 2);
  json += ",";

  json += "\"fiabilidadActual\":";
  json += String(fiabilidadActual, 1);
  json += ",";

  json += "\"tempFinalDisponible\":";
  json += tempFinalDisponible
    ? "true"
    : "false";
  json += ",";

  json += "\"tempFinal\":";
  json += String(tempFinal, 2);
  json += ",";

  json += "\"fiabilidadFinal\":";
  json += String(fiabilidadFinal, 1);
  json += ",";

  json += "\"contadorLecturas\":";
  json += String(contadorLecturasWeb);
  json += ",";

  json += "\"totalLecturas\":";
  json += String(TOTAL_LECTURAS_VALIDAS);
  json += ",";

  json += "\"mlxDetectado\":";
  json += mlxDetectado
    ? "true"
    : "false";
  json += ",";

  json += "\"etapa\":\"";
  json += jsonEscape(nombreEtapa());
  json += "\",";

  json += "\"estadoTemperatura\":\"";
  json += jsonEscape(estadoTemperaturaWeb);
  json += "\",";

  json += "\"mensajeTemperatura\":\"";
  json += jsonEscape(mensajeTemperaturaWeb);
  json += "\"";

  json += "}";

  server.sendHeader(
    "Cache-Control",
    "no-store, no-cache, must-revalidate"
  );

  server.sendHeader(
    "Pragma",
    "no-cache"
  );

  server.send(
    200,
    "application/json",
    json
  );
}

void handleDiagnosticoPeso() {
  server.send_P(200, "text/html", PAGINA_DIAGNOSTICO_PESO);
}

void handleDataPesoDiagnostico() {
  float pesoMostrado = obtenerPesoParaMostrar();
  float alturaParaIMC = alturaMetros;

  if (alturaParaIMC <= 0.0f && alturaFinalDisponible) {
    alturaParaIMC = alturaFinalCM / 100.0f;
  }

  float imc = 0.0f;
  if (pesoMostrado > 1.0f && alturaParaIMC >= 0.50f) {
    imc = pesoMostrado / (alturaParaIMC * alturaParaIMC);
  }

  String estado = clasificarIMC(imc);
  estado = "Informativo: no interviene en el triaje";
  String mensaje;

  if (!hx711Disponible) {
    mensaje = "HX711 sin lectura";
  } else if (!filtroInicializado || !pesoEstableInicializado) {
    mensaje = "esperando lectura del sensor";
  } else if (pesoFinalListo) {
    mensaje = "peso final registrado; continúe con la siguiente etapa";
  } else if (medicionActiva) {
    mensaje = "midiendo y estabilizando el peso";
  } else {
    mensaje = "HX711 conectado; suba a la balanza";
  }

  String json;
  json.reserve(400);
  json = "{";
  json += "\"peso\":" + String(pesoMostrado, 2);
  json += ",\"altura\":" + String(alturaParaIMC, 2);
  json += ",\"imc\":";
  if (imc > 0.0f) json += String(imc, 2);
  else json += "null";
  json += ",\"estado\":\"" + jsonEscape(estado) + "\"";
  json += ",\"hx711\":" + String(hx711Disponible ? "true" : "false");
  json += ",\"midiendo\":" + String(medicionActiva ? "true" : "false");
  json += ",\"final\":" + String(pesoFinalListo ? "true" : "false");
  json += ",\"segundos\":" + String(obtenerSegundosRestantes());
  json += ",\"mensaje\":\"" + jsonEscape(mensaje) + "\"";
  json += "}";

  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.sendHeader("Pragma", "no-cache");
  server.send(200, "application/json", json);
}

void handleDiagnosticoCardio() {
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  server.sendHeader("Pragma", "no-cache");
  server.sendHeader("Expires", "0");
  server.send_P(200, "text/html; charset=utf-8", PAGINA_DIAGNOSTICO_CARDIO);
}

void handleDataCardioDiagnostico() {
  max_actualizarResultadosFinales();
  actualizarBPMUnificado();

  String json;
  json.reserve(15000);
  json = "{";
  json += "\"stage\":" + String((int)etapa);
  json += ",\"instruction\":\"" + jsonEscape(instruccionActual()) + "\"";
  json += ",\"patientId\":\"" + jsonEscape(idPacienteActual) + "\"";
  json += ",\"edad\":" + String(edadPacienteConfirmada ? edadPaciente : 0);
  json += ",\"edadValida\":" + String(edadPacienteConfirmada ? 1 : 0);
  json += ",\"bpm\":" + String(obtenerBPMUnificado(), 1);
  json += ",\"bpmValid\":" + String(obtenerBPMUnificadoValido() ? 1 : 0);
  json += ",\"bpmSource\":\"" + jsonEscape(obtenerFuenteBPMUnificado()) + "\"";

  json += ",\"maxBpm\":" + String(max_bpmCongeladoValido ? max_bpmCongelado : max_bpmFinal, 1);
  json += ",\"maxBpmValid\":" + String((max_bpmCongeladoValido || max_bpmListo) ? 1 : 0);
  json += ",\"spo2\":" + String(max_redondearSpO2MedioAbajo(max_spo2CongeladoValido ? max_spo2Congelado : max_spo2Final), 0);
  json += ",\"spo2Valid\":" + String((max_spo2CongeladoValido || max_spo2Listo) ? 1 : 0);
  json += ",\"maxRaw\":" + String(max_rawIR);
  json += ",\"maxAc\":" + String(max_acLevel, 1);
  json += ",\"maxText\":\"" + jsonEscape(textoMAX()) + "\"";

  json += ",\"pulseBpm\":" + String(pulse_lecturaConfiable ? pulse_bpmCongelado : pulse_bpm, 1);
  json += ",\"pulseBpmValid\":" + String((pulse_bpmAltoConfirmado(
                                             pulse_lecturaConfiable ? pulse_bpmCongelado : pulse_bpm) &&
                                             (pulse_lecturaConfiable || pulse_bpmValido)) ? 1 : 0);
  json += ",\"pulsePicosConsecutivos\":" + String((int)pulse_picosConsecutivosValidos);
  json += ",\"pulsePicosMinimos\":" + String((int)PULSE_MIN_PICOS_CONSECUTIVOS_BPM_ALTO);
  json += ",\"pulseRaw\":" + String(pulse_lecturaCongelada ? pulse_rawCongelado : pulse_rawPulse);
  json += ",\"pulseAc\":" + String(pulse_lecturaCongelada ? pulse_acCongelado : pulse_acLevel, 2);
  json += ",\"pulseText\":\"" + jsonEscape(textoPulso()) + "\"";

  json += ",\"ptt\":" + String(pttEstimadoMs, 1);
  json += ",\"sbp\":" + String(presionSistolica, 1);
  json += ",\"dbp\":" + String(presionDiastolica, 1);
  json += ",\"pressureValid\":" + String(presionValida ? 1 : 0);
  json += ",\"pttText\":\"" + jsonEscape(fuentePTT +
          (pttIntersensorDisponible ? " | Desv.: " + String(pttIntersensorDesviacionMs, 1) + " ms" : "")) + "\"";

  enviarArrayJson(json, "maxSamples", maxGraph, maxGraphCount);
  enviarArrayJson(json, "pulseSamples", pulseGraph, pulseGraphCount);
  enviarArrayJson(json, "pulseGuideSamples", pulseGuiaGraph, pulseGuiaGraphCount);
  json += "}";

  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.sendHeader("Pragma", "no-cache");
  server.send(200, "application/json", json);
}


void handleRoot() {
  // Evita que Chrome conserve una version antigua de la interfaz (por ejemplo,
  // la grafica negra/verde de revisiones previas) despues de cargar firmware nuevo.
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  server.sendHeader("Pragma", "no-cache");
  server.sendHeader("Expires", "0");
  server.send_P(200, "text/html; charset=utf-8", PAGE_HTML);
}

void handleData() {
  max_actualizarResultadosFinales();
  actualizarBPMUnificado();

  float pesoMostrado = obtenerPesoParaMostrar();
  float maxBpmMostrado = max_bpmCongeladoValido ? max_bpmCongelado : max_bpmFinal;
  float spo2Mostrado = max_spo2CongeladoValido ? max_spo2Congelado : max_spo2Final;
  if (spo2Mostrado > 0.0f) spo2Mostrado = max_redondearSpO2MedioAbajo(spo2Mostrado);
  float pulseBpmMostrado = pulse_lecturaConfiable ? pulse_bpmCongelado : pulse_bpm;

  // Temperatura visible:
  // - resultado validado/final si existe;
  // - durante ETAPA_TEMPERATURA, lectura fisica real en vivo aunque todavia
  //   no haya superado los filtros de calidad;
  // - fuera de esa etapa NO se arrastra el valor provisional.
  bool enEtapaTemperatura = (etapa == ETAPA_TEMPERATURA);
  float tempMostrada = 0.0f;
  bool tempMostradaValida = false;
  bool tempMostradaFisicaProvisional = false;

  if (tempFinalDisponible) {
    tempMostrada = tempFinal;
    tempMostradaValida = true;
  } else if (enEtapaTemperatura) {
    if (tempActualDisponible && isfinite(tempActual) && tempActual >= 20.0f && tempActual <= 50.0f) {
      tempMostrada = tempActual;
      tempMostradaValida = true;
      tempMostradaFisicaProvisional = true;
    } else {
      float tempFisicaVista = 0.0f;
      float ambFisicoVista = 0.0f;
      if (temperatura_obtenerFisicaMediana(tempFisicaVista, ambFisicoVista)) {
        tempMostrada = tempFisicaVista;
        tempMostradaValida = true;
        tempMostradaFisicaProvisional = true;
      }
    }
  }

  String json;
  json.reserve(5200);
  json = "{";
  json += "\"stage\":" + String((int)etapa);
  json += ",\"stageName\":\"" + jsonEscape(nombreEtapa()) + "\"";
  json += ",\"instruction\":\"" + jsonEscape(instruccionActual()) + "\"";
  json += ",\"triage\":\"" + jsonEscape(clasificacionTriaje()) + "\"";
  json += ",\"triageLevel\":\"" + jsonEscape(codigoColorTriaje()) + "\"";
  json += ",\"triageReason\":\"" + jsonEscape(motivoClasificacionTriaje()) + "\"";
  json += ",\"patientId\":\"" + jsonEscape(idPacienteActual) + "\"";
  json += ",\"edad\":" + String(edadPacienteConfirmada ? edadPaciente : 0);
  json += ",\"edadValida\":" + String(edadPacienteConfirmada ? 1 : 0);
  json += ",\"perfilEdad\":\"" + jsonEscape(obtenerPerfilEdadPaciente()) + "\"";
  json += ",\"resumenEdad\":\"" + jsonEscape(obtenerResumenTriajePorEdad()) + "\"";
  json += ",\"presionUsadaEnTriaje\":" + String(presionParticipaEnTriajePorEdad() ? 1 : 0);
  json += ",\"remoteConfigured\":" + String(configuracionServidorRemotoCompleta() ? 1 : 0);
  json += ",\"remoteWifi\":" + String(WiFi.status() == WL_CONNECTED ? 1 : 0);
  json += ",\"remoteSent\":" + String(resultadoRemotoEnviado ? 1 : 0);
  json += ",\"remotePending\":" + String(resultadoRemotoPendiente ? 1 : 0);
  json += ",\"remoteStatus\":\"" + jsonEscape(obtenerEstadoServidorRemotoTexto()) + "\"";
  json += ",\"wifiSsid\":\"" + jsonEscape(wifiInternetSSIDActual) + "\"";
  json += ",\"bpm\":" + String(obtenerBPMUnificado(), 1);
  json += ",\"bpmValid\":" + String(obtenerBPMUnificadoValido() ? 1 : 0);
  json += ",\"bpmSource\":\"" + jsonEscape(obtenerFuenteBPMUnificado()) + "\"";
  json += ",\"pesoAlturaFrozen\":" + String(pesoAlturaCongelados ? 1 : 0);
  json += ",\"temperatureFrozen\":" + String(temperaturaCongelada ? 1 : 0);
  json += ",\"cardioFrozen\":" + String(cardiovascularCongelado ? 1 : 0);

  json += ",\"peso\":" + String(pesoMostrado, 2);
  json += ",\"pesoValid\":" + String((pesoMostrado > 0.0f) ? 1 : 0);
  json += ",\"pesoText\":\"" + jsonEscape(textoPeso()) + "\"";

  json += ",\"altura\":" + String(roundf(alturaFinalDisponible ? alturaFinalCM : ultimaAlturaPersona), 0);
  json += ",\"alturaValid\":" + String((alturaFinalDisponible || ultimaAlturaPersona > 0.0f) ? 1 : 0);
  json += ",\"alturaText\":\"" + jsonEscape(textoAltura()) + "\"";

  json += ",\"imc\":" + String(imcFinal, 2);
  json += ",\"imcValid\":" + String((imcFinal > 0.0f) ? 1 : 0);
  json += ",\"imcEstado\":\"" + jsonEscape(estadoIMCFinal) + "\"";

  json += ",\"temp\":" + String(tempMostrada, 2);
  json += ",\"tempValid\":" + String(tempMostradaValida ? 1 : 0);
  String tempTextoVisible = estadoTemperaturaWeb + " | " + mensajeTemperaturaWeb;
  float tempFiabilidadVisible = tempFinalDisponible ? fiabilidadFinal : fiabilidadActual;
  if (tempMostradaFisicaProvisional) {
    tempTextoVisible = "Lectura instantanea del MLX90614 durante la medicion; esperando validacion";
    tempFiabilidadVisible = 0.0f;
  }
  json += ",\"tempText\":\"" + jsonEscape(tempTextoVisible) + " | Fiabilidad: " + String(tempFiabilidadVisible, 1) + "%\"";

  json += ",\"maxBpm\":" + String(maxBpmMostrado, 1);
  json += ",\"maxBpmValid\":" + String((max_bpmCongeladoValido || max_bpmListo) ? 1 : 0);
  json += ",\"maxText\":\"" + jsonEscape(textoMAX()) + "\"";

  json += ",\"spo2\":" + String(spo2Mostrado, 0);
  json += ",\"spo2Valid\":" + String((max_spo2CongeladoValido || max_spo2Listo) ? 1 : 0);

  json += ",\"pulseBpm\":" + String(pulseBpmMostrado, 1);
  json += ",\"pulseBpmValid\":" + String((pulse_bpmAltoConfirmado(
                                             pulse_lecturaConfiable ? pulse_bpmCongelado : pulse_bpm) &&
                                             (pulse_lecturaConfiable || pulse_bpmValido)) ? 1 : 0);
  json += ",\"pulsePicosConsecutivos\":" + String((int)pulse_picosConsecutivosValidos);
  json += ",\"pulsePicosMinimos\":" + String((int)PULSE_MIN_PICOS_CONSECUTIVOS_BPM_ALTO);
  json += ",\"pulseText\":\"" + jsonEscape(textoPulso()) + "\"";

  bool pulseGraficaEstabilizando = pulse_sensorActivo && !pulse_lecturaCongelada &&
    (millis() - pulse_sensorDetectedTime < PULSE_GRAFICA_INICIO_RAPIDO_MS);
  if (pulse_enEstabilizacionAdicionalActiva()) pulseGraficaEstabilizando = true;

  json += ",\"pulseGraphCount\":" + String(pulseGraphCount);
  json += ",\"pulseGraphStabilizing\":" + String(pulseGraficaEstabilizando ? 1 : 0);
  json += ",\"pulseStabilizationRemaining\":" + String(pulse_segundosEstabilizacionRestantes());
  json += ",\"pulseBaseTimeTotal\":" + String(pulse_limiteBaseConEstabilizacionExtraMs() / 1000UL);

  json += ",\"extensionPesoAltura\":" + String(extensionPesoAlturaActiva ? 1 : 0);
  json += ",\"extensionTemperatura\":" + String(extensionTemperaturaActiva ? 1 : 0);
  json += ",\"extensionMAX\":" + String(extensionMAXActiva ? 1 : 0);
  json += ",\"extensionPulso\":" + String(extensionPulsoActiva ? 1 : 0);
  json += ",\"maxFallback\":" + String((maxBPMValorRespaldoForzado || maxSpO2ValorRespaldoForzado) ? 1 : 0);
  json += ",\"pulseFallback\":" + String(pulseBPMValorRespaldoForzado ? 1 : 0);
  json += ",\"tempFallback\":" + String(temperaturaValorRespaldoForzado ? 1 : 0);

  json += ",\"ptt\":" + String(pttEstimadoMs, 1);
  json += ",\"sbp\":" + String(presionSistolica, 1);
  json += ",\"dbp\":" + String(presionDiastolica, 1);
  json += ",\"pressureValid\":" + String(presionValida ? 1 : 0);
  json += ",\"pttText\":\"" + jsonEscape(fuentePTT +
          (pttIntersensorDisponible ? " | Desv.: " + String(pttIntersensorDesviacionMs, 1) + " ms" : "")) + "\"";

  enviarArrayJson(json, "pulseSamples", pulseGraph, pulseGraphCount);

  json += "}";

  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.sendHeader("Pragma", "no-cache");
  server.send(200, "application/json", json);
}

void realizarTara() {
  if (!balanza.wait_ready_timeout(2000)) {
    hx711Disponible = false;
    server.send(503, "text/plain", "El HX711 no esta respondiendo.");
    return;
  }

  Serial.println();
  Serial.println("Realizando tara desde la interfaz web...");
  Serial.println("Retire todo el peso de la balanza.");
  balanza.tare(25);
  reiniciarSistemaCompleto();
  hx711Disponible = true;
  ultimaLecturaValida = millis();
  ultimaLecturaSensor = millis();
  Serial.println("Tara completada.");
  server.send(200, "text/plain", "Tara completada. Sistema reiniciado.");
}

void guardarAltura() {
  if (!server.hasArg("valor")) {
    server.send(400, "text/plain", "No se recibio la altura.");
    return;
  }

  String valorTexto = server.arg("valor");
  valorTexto.replace(",", ".");
  float nuevaAltura = valorTexto.toFloat();

  if (nuevaAltura < 0.50f || nuevaAltura > 2.50f) {
    server.send(400, "text/plain", "La altura debe estar entre 0.50 y 2.50 metros.");
    return;
  }

  alturaMetros = nuevaAltura;
  alturaFinalCM = nuevaAltura * 100.0f;
  alturaFinalDisponible = true;
  if (pesoFinalListo) {
    imcFinal = pesoFinal / (alturaMetros * alturaMetros);
    estadoIMCFinal = clasificarIMC(imcFinal);
    estadoIMCFinal = "Informativo: no interviene en el triaje";
  }
  server.send(200, "text/plain", "Altura manual guardada correctamente.");
}


void handleGuardarEdad() {
  if (etapa != ETAPA_ESPERANDO_PACIENTE || medicionActiva || idPacienteAsignado) {
    server.send(409, "text/plain", "La edad solo puede registrarse antes de iniciar una nueva medicion.");
    return;
  }

  if (!server.hasArg("edad")) {
    server.send(400, "text/plain", "No se recibio la edad del paciente.");
    return;
  }

  String edadTexto = server.arg("edad");
  edadTexto.trim();

  bool edadTextoEsEntera = edadTexto.length() > 0;
  for (unsigned int i = 0; i < edadTexto.length(); i++) {
    char caracter = edadTexto.charAt(i);
    if (caracter < '0' || caracter > '9') {
      edadTextoEsEntera = false;
      break;
    }
  }

  int nuevaEdad = edadTextoEsEntera ? edadTexto.toInt() : 0;

  if (!edadTextoEsEntera || nuevaEdad < 1 || nuevaEdad > 120) {
    server.send(400, "text/plain", "La edad debe ser un numero entero entre 1 y 120 años.");
    return;
  }

  edadPaciente = nuevaEdad;
  edadPacienteConfirmada = true;

  RangosFrecuenciaCardiacaEdad rangos = obtenerRangosFrecuenciaCardiacaPorEdad(edadPaciente);
  Serial.println();
  Serial.println("========== EDAD REGISTRADA ==========");
  Serial.print("Edad del paciente: ");
  Serial.print(edadPaciente);
  Serial.println(" años");
  Serial.print("Perfil: ");
  Serial.println(rangos.nombrePerfil);
  Serial.print("FC estable configurada: ");
  Serial.print(rangos.estableMin, 0);
  Serial.print(" a ");
  Serial.print(rangos.estableMax, 0);
  Serial.println(" BPM");
  Serial.println("La balanza ya puede iniciar la secuencia.");
  Serial.println("=====================================");

  server.send(200, "text/plain", "Edad registrada. Ya puede subir a la balanza.");
}

void handleReset() {
  reiniciarSistemaCompleto();
  server.send(200, "text/plain", "OK");
}

// =====================================================
//          CONTROL DE ESPERA ENTRE SENALES
// =====================================================
uint8_t obtenerSegundosRestantesTransicion() {
  if (!transicionEntreSenalesActiva) return 0;

  unsigned long transcurrido = millis() - inicioTransicionEntreSenales;
  if (transcurrido >= TIEMPO_ESPERA_ENTRE_SENALES_MS) return 0;

  unsigned long restante = TIEMPO_ESPERA_ENTRE_SENALES_MS - transcurrido;
  return (restante + 999UL) / 1000UL;
}

void iniciarEsperaEntreSenales(DestinoTransicion destino, const String &mensaje) {
  transicionEntreSenalesActiva = true;
  destinoTransicion = destino;
  inicioTransicionEntreSenales = millis();
  mensajeTransicionEntreSenales = mensaje;

  Serial.println();
  Serial.println("========== PAUSA ENTRE SENSORES ==========");
  Serial.println(mensajeTransicionEntreSenales);
  Serial.print("Tiempo de preparacion: ");
  Serial.print(TIEMPO_ESPERA_ENTRE_SENALES_MS / 1000UL);
  Serial.println(" segundos.");
  Serial.println("Los valores finalizados permanecen congelados.");
  Serial.println("==========================================");
}

void actualizarEsperaEntreSenales() {
  if (!transicionEntreSenalesActiva) return;

  if (millis() - inicioTransicionEntreSenales < TIEMPO_ESPERA_ENTRE_SENALES_MS) return;

  DestinoTransicion destinoPendiente = destinoTransicion;
  transicionEntreSenalesActiva = false;
  destinoTransicion = DESTINO_NINGUNO;
  inicioTransicionEntreSenales = 0;

  if (destinoPendiente == DESTINO_TEMPERATURA) {
    iniciarEtapaTemperatura();
    return;
  }

  if (destinoPendiente == DESTINO_CARDIOVASCULAR) {
    iniciarEtapaCardiovascular();
    return;
  }

  if (destinoPendiente == DESTINO_PRESION) {
    etapa = ETAPA_PRESION;
    Serial.println("Pausa terminada. Calculando presion arterial experimental.");
    return;
  }
}

// =====================================================
//       INICIO DE LA SUBETAPA DEL SENSOR DEL LOBULO
// =====================================================
void iniciarSubEtapaPulsoLobulo() {
  subEtapaCardiovascular = SUBETAPA_CARDIO_PULSO_LOBULO;
  inicioSubEtapaCardiovascular = millis();
  avisoCambioASensorPulsoMostrado = true;

  // Se repite la preparacion inmediatamente antes de la lectura real para
  // evitar que el nivel base tomado durante el MAX30102 quede desactualizado.
  // No se elimina ni se cambia ningun filtro original del sensor analogico.
  pulse_prepararMedicion();
  pulse_habilitarMuestreoFijo500Hz(true);
  limpiarGraficaPulso();

  // IMPORTANTE: la adquisicion visual se inicia al entrar a la subetapa del
  // lobulo, no cuando el algoritmo de calidad decide que el contacto ya es
  // valido. De esta forma siempre existen los 30 s de grafica (10 + 20), aun
  // si el BPM del lobulo finalmente es rechazado.
  pulseGraficaSesionIniciada = true;
  pulseGraficaInicioMs = millis();
  pulse_plotDecimationCounter = 0;
  pulse_graficaLentaContador = 0;
  pulse_resetPromedioGrafica();
  pulse_plotAnteriorRobusto = 2048.0f;

  Serial.println();
  Serial.println("========== SUBETAPA SENSOR DEL LOBULO ==========");
  Serial.println("MAX30102 ya esta congelado y deja de procesarse.");
  Serial.println("Coloque ahora el sensor de pulso en el lobulo de la oreja.");
  Serial.println("La medicion del lobulo durara 20 segundos desde que detecte senal.");
  Serial.println("Se agregan 10 segundos de estabilizacion antes de aceptar muestras de BPM.");
  Serial.println("Tiempo base total desde deteccion: 30 s; luego se agregan 10 s extra solo si la lectura no es confiable.");

  Serial.println("================================================");
}

// =====================================================
//             INICIO DE ETAPA CARDIOVASCULAR
// =====================================================
void iniciarEtapaCardiovascular() {
  etapa = ETAPA_CARDIOVASCULAR;
  cardiovascularCongelado = false;
  subEtapaCardiovascular = SUBETAPA_CARDIO_MAX30102;
  inicioSubEtapaCardiovascular = millis();
  avisoCambioASensorPulsoMostrado = false;
  reiniciarEstimacionPTTIntersensor();

  max_fingerPresent = false;
  max_previousFingerPresent = false;
  max_fingerScore = 0;
  max_sensorSaturado = false;
  max_estabilizando = false;
  max_resetBPM();
  max_resetDatos();
  max_resetFiltrosConValor(50000);
  limpiarGraficaMAX();

  if (max_sensorInicializado) {
    // Una nueva medicion siempre arranca desde un nivel moderado, aunque la
    // medicion anterior haya necesitado mayor intensidad.
    max_ledBrightness = 58;
    max_perfilOptico = MAX_PERFIL_MEDIO;
    max_aplicarPerfilOptico();
    max_aplicarLED();
    max30102.clearFIFO();
  }

  pulse_prepararMedicion();

  Serial.println();
  Serial.println("========== ETAPA CARDIOVASCULAR ==========");
  Serial.println("Coloque el dedo en MAX30102 y el sensor de pulso en el lobulo.");
  Serial.println("Ambos sensores se procesan dentro de la misma etapa.");
  Serial.println("La interfaz muestra una sola grafica: PPG real del lobulo.");
  Serial.println("==========================================");

  Serial.println("MODO SECUENCIAL ACTIVO:");
  Serial.println("1) Primero MAX30102 durante 20 segundos.");
  Serial.println("2) Pausa de 4 segundos para cambiar de sensor.");
  Serial.println("3) Luego sensor del lobulo durante 20 segundos.");
  Serial.println("No coloque ambos sensores al mismo tiempo.");
}

void reiniciarSistemaCompleto() {
  edadPaciente = 0;
  edadPacienteConfirmada = false;
  reiniciarIdentificacionPacienteActual();
  reiniciarEstadoServidorRemoto();
  reiniciarBPMUnificado();
  etapa = ETAPA_ESPERANDO_PACIENTE;

  transicionEntreSenalesActiva = false;
  destinoTransicion = DESTINO_NINGUNO;
  inicioTransicionEntreSenales = 0;
  mensajeTransicionEntreSenales = "Preparando la siguiente medicion.";

  pesoAlturaCongelados = false;
  temperaturaCongelada = false;
  cardiovascularCongelado = false;
  subEtapaCardiovascular = SUBETAPA_CARDIO_MAX30102;
  inicioSubEtapaCardiovascular = 0;
  avisoCambioASensorPulsoMostrado = false;

  extensionPesoAlturaEvaluada = false;
  extensionPesoAlturaActiva = false;
  pesoValorRespaldoForzado = false;
  alturaValorRespaldoForzado = false;
  extensionTemperaturaEvaluada = false;
  extensionTemperaturaActiva = false;
  temperaturaValorRespaldoForzado = false;
  extensionMAXEvaluada = false;
  extensionMAXActiva = false;
  maxBPMValorRespaldoForzado = false;
  maxSpO2ValorRespaldoForzado = false;
  extensionPulsoEvaluada = false;
  extensionPulsoActiva = false;
  pulseBPMValorRespaldoForzado = false;
  pulse_extensionExtraDesbloqueada = false;


  presionValida = false;
  bpmReconciliado = false;
  bpmPacienteFinal = 0;
  pttEstimadoMs = 0;
  presionSistolica = 0;
  presionDiastolica = 0;
  reiniciarEstimacionPTTIntersensor();

  reiniciarFiltros();
  prepararMedicionAltura();

  tempActualDisponible = false;
  tempFinalDisponible = false;
  medicionFinalizadaWeb = false;
  tempActual = 0;
  fiabilidadActual = 0;
  tempFinal = 0;
  fiabilidadFinal = 0;
  tempAmbienteFinal = 0;
  contadorLecturasWeb = 0;
  estadoTemperaturaWeb = "Esperando medicion";
  mensajeTemperaturaWeb = "Sistema listo";
  mayorFiabilidadTemperatura = -1.0f;
  totalLecturasTemperaturaValidas = 0;

  max_fingerPresent = false;
  max_previousFingerPresent = false;
  max_fingerScore = 0;
  max_sensorSaturado = false;
  max_estabilizando = false;
  max_resetBPM();
  max_resetDatos();
  max_resetFiltrosConValor(50000);
  limpiarGraficaMAX();

  pulse_habilitarMuestreoFijo500Hz(false);
  pulse_sensorActivo = false;
  pulse_previousSensorActivo = false;
  pulse_fingerPresent = false;
  pulse_previousFingerPresent = false;
  pulse_dedoHumanoConfirmado = false;
  pulse_fingerScore = 0;
  pulse_resetBPM();
  pulse_resetSenal();
  pulse_limpiarLecturaConfiable();
  limpiarGraficaPulso();

  if (max_sensorInicializado) {
    max_apagarLEDsReposo();
    max30102.clearFIFO();
  }

  Serial.println();
  Serial.println("Sistema completo reiniciado. Suba a la balanza para comenzar.");
  Serial.println("Antes de subir, registre la edad del nuevo paciente en la interfaz.");
}

// =====================================================
//                         SETUP
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(1200);

  // Modo termico: 160 MHz conserva margen suficiente para el procesamiento
  // de sensores y reduce el consumo/calor respecto de 240 MHz.
  setCpuFrequencyMhz(160);

  inicializarIdentificacionPacientes();
  inicializarConfiguracionWiFiInternet();

  Serial.println();
  Serial.println("====================================================");
  Serial.println(" SISTEMA MULTINIVEL DE TRIAJE AUTOMATIZADO - ESP32");
  Serial.println("====================================================");

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  analogReadResolution(12);
  analogSetPinAttenuation(PULSE_PIN, ADC_11db);
  pulse_inicializarMuestreoFijo500Hz();

  // Primer bus I2C: MLX90614
  Wire.begin(MLX_SDA_PIN, MLX_SCL_PIN);
  Wire.setClock(50000);

  // Segundo bus I2C independiente: MAX30102
  I2C_MAX.begin(MAX_SDA_PIN, MAX_SCL_PIN, 100000);

  if (!mlx.begin(0x5A, &Wire)) {
    mlxDetectado = false;
    Serial.println("ADVERTENCIA: MLX90614 no detectado. Se reintentara durante su etapa.");
  } else {
    mlxDetectado = true;
    Serial.println("MLX90614 detectado correctamente.");
    for (int i = 0; i < 5; i++) {
      mlx.readObjectTempC();
      mlx.readAmbientTempC();
      delay(200);
    }
  }

  balanza.begin(HX711_DT, HX711_SCK);
  balanza.set_gain(128);
  balanza.set_scale(FACTOR_CALIBRACION);

  Serial.println("Buscando HX711...");
  if (balanza.wait_ready_timeout(3000)) {
    hx711Disponible = true;
    Serial.println("HX711 detectado. Realizando tara inicial...");
    Serial.println("Mantenga la balanza completamente vacia.");
    delay(1500);
    balanza.tare(25);
    reiniciarFiltros();
    ultimaLecturaValida = millis();
    ultimaLecturaSensor = millis();
    Serial.println("Tara inicial completada.");
    Serial.print("Correccion aplicada: -");
    Serial.print(OFFSET_PESO_KG, 2);
    Serial.println(" kg");
  } else {
    hx711Disponible = false;
    Serial.println("ADVERTENCIA: HX711 sin lectura. La interfaz se iniciara de todas formas.");
  }

  limpiarGraficaMAX();
  limpiarGraficaPulso();
  prepararMedicionAltura();

  iniciarWiFiAP();
  iniciarWiFiInternet();
  reiniciarEstadoServidorRemoto();

  server.on("/", HTTP_GET, handleRoot);
  server.on("/data", HTTP_GET, handleData);
  server.on("/nube", HTTP_GET, handleEstadoNube);
  server.on("/nube/reenviar", HTTP_POST, handleReenviarNube);
  server.on("/wifi/configurar", HTTP_POST, handleGuardarWiFiInternet);
  server.on("/edad", HTTP_POST, handleGuardarEdad);
  server.on("/reset", HTTP_POST, handleReset);
  server.on("/tara", HTTP_POST, realizarTara);
  server.on("/altura", HTTP_POST, guardarAltura);
  server.on("/diagnostico/temperatura-altura", HTTP_GET, handleDiagnosticoTemperaturaAltura);
  server.on("/diagnostico/temperatura-altura/data", HTTP_GET, handleDataTemperaturaAlturaDiagnostico);
  server.on("/diagnostico/peso", HTTP_GET, handleDiagnosticoPeso);
  server.on("/diagnostico/peso/data", HTTP_GET, handleDataPesoDiagnostico);
  server.on("/diagnostico/cardio", HTTP_GET, handleDiagnosticoCardio);
  server.on("/diagnostico/cardio/data", HTTP_GET, handleDataCardioDiagnostico);
  server.onNotFound([]() {
    server.send(404, "text/plain", "Ruta no encontrada.");
  });
  server.begin();

  Serial.println("Servidor web iniciado.");
  Serial.print("Conectese a: "); Serial.println(AP_SSID);
  Serial.print("Clave: "); Serial.println(AP_PASS);
  Serial.println("Abra: http://192.168.4.1");
  Serial.print("Estado remoto: "); Serial.println(obtenerEstadoServidorRemotoTexto());
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("IP obtenida del router: "); Serial.println(WiFi.localIP());
  }
}

// =====================================================
//                         LOOP
// =====================================================
void loop() {
  server.handleClient();
  actualizarPeso();
  actualizarServidorRemoto();

  if (transicionEntreSenalesActiva) {
    actualizarEsperaEntreSenales();
    delay(2);
    return;
  }

  if (etapa == ETAPA_PESO_ALTURA) {
    actualizarAltura();

    if (pesoFinalListo && !pesoAlturaCongelados) {
      finalizarMedicionAltura();
      pesoAlturaCongelados = true;

      Serial.println("Peso, estatura e IMC congelados.");
      iniciarEsperaEntreSenales(
        DESTINO_TEMPERATURA,
        "Peso y estatura finalizados. Acerquese al sensor de temperatura cuando termine la cuenta regresiva."
      );
    }
  }
  else if (etapa == ETAPA_TEMPERATURA) {
    actualizarEtapaTemperatura();
  }
  else if (etapa == ETAPA_CARDIOVASCULAR) {
    // El MAX30102 se procesa exclusivamente en su propia subetapa.
    if (subEtapaCardiovascular == SUBETAPA_CARDIO_MAX30102) {
    // ---------------- MAX30102 ----------------
    static unsigned long ultimoIntentoMAX = 0;
    static unsigned long ultimoChequeoMAX = 0;

    if (!max_sensorInicializado) {
      if (millis() - ultimoIntentoMAX >= 1500UL) {
        ultimoIntentoMAX = millis();
        max_sensorInicializado = max_iniciarSensor();
      }
    } else {
      if (millis() - ultimoChequeoMAX >= 3000UL) {
        ultimoChequeoMAX = millis();
        if (!max_sensorConectado()) {
          Serial.println("MAX30102 desconectado.");
          max_sensorInicializado = false;
          if (!max_medicionCongelada) {
            max_fingerPresent = false;
            max_sensorSaturado = false;
            max_resetBPM();
            max_resetDatos();
            max_graphActive = false;
            limpiarGraficaMAX();
          }
        }
      }

      if (max_sensorInicializado && !max_medicionCongelada) {
        max30102.check();
        int muestrasProcesadas = 0;
        while (max30102.available() && muestrasProcesadas < 10) {
          uint32_t red = max30102.getRed();
          uint32_t ir = max30102.getIR();
          max30102.nextSample();
          max_procesarMuestra(red, ir);
          muestrasProcesadas++;
        }
        max_actualizarGrafica();
      }
    }
    }

    // Cuando el MAX30102 completa sus 20 segundos, se congela y se inicia
    // una pausa real. Durante esta pausa no se procesa ninguno de los dos
    // sensores cardiovasculares.
    if (subEtapaCardiovascular == SUBETAPA_CARDIO_MAX30102 &&
        max_medicionCongelada) {
      subEtapaCardiovascular = SUBETAPA_CARDIO_PAUSA_MAX_A_PULSO;
      inicioSubEtapaCardiovascular = millis();
      avisoCambioASensorPulsoMostrado = false;
      limpiarGraficaPulso();

      Serial.println();
      Serial.println("========== CAMBIO DE SENSOR ==========");
      Serial.println("MAX30102 finalizado y congelado.");
      Serial.println("Retire el dedo del MAX30102.");
      Serial.println("Prepare el sensor para el lobulo de la oreja.");
      Serial.print("Tiempo de pausa: ");
      Serial.print(TIEMPO_PAUSA_MAX_A_PULSO_MS / 1000UL);
      Serial.println(" segundos.");
      Serial.println("======================================");
    }

    if (subEtapaCardiovascular == SUBETAPA_CARDIO_PAUSA_MAX_A_PULSO &&
        millis() - inicioSubEtapaCardiovascular >= TIEMPO_PAUSA_MAX_A_PULSO_MS) {
      iniciarSubEtapaPulsoLobulo();
    }

    // ---------------- SENSOR DEL LOBULO ----------------
    // El ADC del lobulo se lee solo despues de finalizar el MAX30102.
    if (subEtapaCardiovascular == SUBETAPA_CARDIO_PULSO_LOBULO) {
    if (!pulse_lecturaCongelada) pulse_loopStep();
    }

    if (subEtapaCardiovascular == SUBETAPA_CARDIO_PULSO_LOBULO &&
        pulse_lecturaCongelada) {
      subEtapaCardiovascular = SUBETAPA_CARDIO_COMPLETA;
      inicioSubEtapaCardiovascular = millis();
    }
    actualizarBPMUnificado();

    // Cuando ambos sensores terminaron, sus valores se congelan y luego se calcula la presion.
    if (max_medicionCongelada && pulse_lecturaCongelada && !cardiovascularCongelado) {
      cardiovascularCongelado = true;
      actualizarBPMUnificado();

      Serial.println("BPM y SpO2 congelados para el resultado final.");
      iniciarEsperaEntreSenales(
        DESTINO_PRESION,
        "Lecturas cardiovasculares finalizadas. Puede retirar el dedo y el sensor del lobulo."
      );
    }
  }
  else if (etapa == ETAPA_PRESION) {
    calcularPresionPTT();
  }
  else {
    // ETAPA_ESPERANDO_PACIENTE o ETAPA_FINAL:
    // se mantiene el servidor web y las lecturas finales congeladas.
  }

  delay(2);
}  
