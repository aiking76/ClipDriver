#include "Radio.h"
#if CLIP_BLE
#include <Arduino.h>
#include <BLEDevice.h>
#include <BLE2902.h>
#include <mbedtls/gcm.h>
#include <mbedtls/md.h>

namespace {
const uint8_t key[] = {
#include "../.codex-local/clip_key.h"
};
static_assert(sizeof(key)==32, "Invalid BLE key");
constexpr char serviceId[] = "926bd751-3534-46d1-a314-cdc61c7ce351";
BLECharacteristic *challenge, *rx, *tx;
BLEServer *server;
SemaphoreHandle_t io;
mbedtls_gcm_context cipher;
uint32_t sent, received, connectedAt;
uint16_t mtu, conn;
uint8_t nonces[32];  // board challenge followed by host random
bool connected, expired;
esp_gatt_if_t iface;

// Only this small mailbox is shared with the 1 kHz task.
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
struct Message { char line[32]; uint32_t stamp; };
Message messages[8];
unsigned head, count;
bool live, stopPending;
uint32_t last;

void invalidate() {
    stopPending |= live;
    live = false;
    count = 0;
}

void sendPacket(const char *data, size_t n) {
    uint8_t buf[512], iv[12] = {1};
    if (++sent == 0) { expired=true; return; }
    memcpy(iv+8,&sent,4);
    memcpy(buf,&sent,4);
    uint32_t now=millis();
    memcpy(buf+4,&now,4);
    if (!mbedtls_gcm_crypt_and_tag(&cipher,MBEDTLS_GCM_ENCRYPT,n,iv,12,buf,8,
            (const uint8_t*)data,buf+8,16,buf+8+n))
        esp_ble_gatts_send_indicate(iface,conn,tx->getHandle(),24+n,buf,false);
}

void receive(const uint8_t *p, int n) {
    if (expired || mtu<80) return;
    if (!received) {
        if (n<41 || n>71) return;
        memcpy(nonces+16,p,16);
        p+=16;
        n-=16;
        uint8_t session[32];
        if (mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256),
                            key,sizeof key,nonces,sizeof nonces,session) ||
            mbedtls_gcm_setkey(&cipher,MBEDTLS_CIPHER_ID_AES,session,256)) return;
    }
    if (n<25 || n>55) return;
    uint32_t seq,stamp;
    memcpy(&seq,p,4);
    memcpy(&stamp,p+4,4);
    if (seq<=received) return;
    uint8_t iv[12]={};
    memcpy(iv+8,p,4);
    Message msg={};
    msg.stamp=stamp;
    if (mbedtls_gcm_auth_decrypt(&cipher,n-24,iv,12,p,8,p+n-16,16,p+8,
                                 (uint8_t*)msg.line)) return;
    for (int i=0;i<n-24;i++) if (msg.line[i]<32 || msg.line[i]>126) return;
    bool ping=msg.line[0]=='?';
    bool accepted=false;
    portENTER_CRITICAL(&mux);
    uint32_t now=millis();
    if ((!received && ping) || (live && now-last<500 && now-stamp<400)) {
        if (!ping && count==8) invalidate();
        else {
            live=true;
            last=now;
            received=seq;
            accepted=true;
            if (!ping) messages[(head+count++)%8]=msg;
        }
    }
    portEXIT_CRITICAL(&mux);
    if (accepted && ping) sendPacket(msg.line,n-24);
}

void event(esp_gatts_cb_event_t ev, esp_gatt_if_t id, esp_ble_gatts_cb_param_t *p) {
    if (!tx) return;
    xSemaphoreTake(io,portMAX_DELAY);
    if (ev==ESP_GATTS_CONNECT_EVT) {
        iface=id;
        conn=p->connect.conn_id;
        connected=true;
        expired=false;
        connectedAt=millis();
        mtu=23;
        sent=received=0;
        esp_fill_random(nonces,16);
        challenge->setValue(nonces,16);
    } else if (ev==ESP_GATTS_MTU_EVT) {
        mtu=p->mtu.mtu;
    } else if (ev==ESP_GATTS_WRITE_EVT && connected && !p->write.is_prep &&
               p->write.handle==rx->getHandle() && p->write.conn_id==conn) {
        receive(p->write.value,p->write.len);
    } else if (ev==ESP_GATTS_DISCONNECT_EVT) {
        connected=false;
        portENTER_CRITICAL(&mux);
        invalidate();
        portEXIT_CRITICAL(&mux);
        BLEDevice::startAdvertising();
    }
    xSemaphoreGive(io);
}
}

int radioPoll(char (&line)[32]) {
    int result=0;
    portENTER_CRITICAL(&mux);
    if (live && (millis()-last>=500 || (count && millis()-messages[head].stamp>=400)))
        invalidate();
    if (stopPending) {
        stopPending=false;
        result=-1;
    } else if (live && count) {
        memcpy(line,messages[head].line,32);
        head=(head+1)%8;
        --count;
        result=1;
    }
    portEXIT_CRITICAL(&mux);
    return result;
}

void radioLog(const char *line) {
    if (!io || !xSemaphoreTake(io,pdMS_TO_TICKS(5))) return;
    portENTER_CRITICAL(&mux);
    bool active=live;
    portEXIT_CRITICAL(&mux);
    if (connected && !expired) {
        if (active && mtu>=80) {
            size_t left=strlen(line);
            while (left && !expired) {
                size_t n=std::min(left,size_t(std::min<int>(mtu-27,488)));
                sendPacket(line,n);
                left-=n;
                line+=n;
            }
        } else if (received || millis()-connectedAt>10000) {
            expired=true;
            server->disconnect(conn);
        }
    }
    xSemaphoreGive(io);
}

void radioStart() {
    io=xSemaphoreCreateMutex();
    if (!io) return;
    mbedtls_gcm_init(&cipher);
    BLEDevice::init("ClipDriver");
    BLEDevice::setMTU(517);
    server=BLEDevice::createServer();
    auto service=server->createService(serviceId);
    challenge=service->createCharacteristic("926bd752-3534-46d1-a314-cdc61c7ce351",BLECharacteristic::PROPERTY_READ);
    rx=service->createCharacteristic("926bd753-3534-46d1-a314-cdc61c7ce351",BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
    tx=service->createCharacteristic("926bd754-3534-46d1-a314-cdc61c7ce351",BLECharacteristic::PROPERTY_NOTIFY);
    tx->addDescriptor(new BLE2902());
    BLEDevice::setCustomGattsHandler(event);
    service->start();
    auto adv=BLEDevice::getAdvertising();
    adv->addServiceUUID(serviceId);
    adv->setScanResponse(true);
    adv->start();
}
#endif
