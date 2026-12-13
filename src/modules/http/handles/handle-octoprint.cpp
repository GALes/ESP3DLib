/*
 handle-octoprint.cpp - OctoPrint API emulation for slicers

 Lets OrcaSlicer / PrusaSlicer use their "OctoPrint" host with ESP3D. Unlike the
 "ESP3D" host (which cuts the name to 8.3 before uploading), the OctoPrint host
 sends the full file name, so it ends on the SD with its long name.

 Only two calls are needed:
   GET  /api/version      -> {"api":..,"server":..,"text":"OctoPrint ..."} (connection test)
   POST /api/files/local  -> multipart: file, print (true/false), path (optional folder)
 The upload itself goes through SDFileupload (same 8 KB blocks as /sdfiles).

 This code is free software; you can redistribute it and/or
 modify it under the terms of the GNU Lesser General Public
 License as published by the Free Software Foundation; either
 version 2.1 of the License, or (at your option) any later version.
*/
#include "../../../include/esp3d_config.h"
#if defined (HTTP_FEATURE) && defined(SD_DEVICE)
#include "../http_server.h"
#if defined (ARDUINO_ARCH_ESP32)
#include <WebServer.h>
#endif //ARDUINO_ARCH_ESP32
#if defined (ARDUINO_ARCH_ESP8266)
#include <ESP8266WebServer.h>
#endif //ARDUINO_ARCH_ESP8266
#include "../../authentication/authentication_service.h"
#include "../../filesystem/esp_sd.h"
#include "../../../core/esp3doutput.h"
#if defined(ESP3DLIB_ENV)
#include "../../../include/Marlin/cardreader.h"
#endif // ESP3DLIB_ENV

//print=true job waiting for the SD (see handlePendingPrint)
enum { OCTO_PRINT_IDLE = 0, OCTO_PRINT_WAIT_FREE, OCTO_PRINT_WAIT_OPEN };
static uint8_t octo_print_state = OCTO_PRINT_IDLE;
static uint8_t octo_print_tries = 0;
static uint32_t octo_print_start = 0, octo_print_time = 0;
static String octo_print_path;

static void octoEcho(const String & msg)
{
    ESP3DOutput out(ESP_ECHO_SERIAL_CLIENT);
    out.printMSG(msg.c_str());
}

// Longest "M23 <path>" Marlin accepts is MAX_CMD_SIZE-1 = 95 characters
#define OCTO_MAX_PATH 91

// FAT and Marlin safe characters only: non ASCII, spaces, ';' (G-code comment) and
// the characters FAT forbids become '_' (one '_' per UTF-8 character)
static String octoClean(const String & in, bool keepSlash)
{
    String out;
    out.reserve(in.length());
    for (size_t i = 0; i < in.length(); i++) {
        unsigned char c = (unsigned char)in[i];
        if (c >= 0x80) {
            if ((c & 0xC0) != 0x80) {
                out += '_';
            }
            continue;
        }
        if (c == '/' && keepSlash) {
            out += '/';
        } else if (c < 0x20 || c == 0x7F || strchr(" /;\"*:<>?|\\", c)) {
            out += '_';
        } else {
            out += (char)c;
        }
    }
    return out;
}

// SD path ("/folder/name.gcode") for the file name and optional folder of the request
String HTTP_Server::octoSDName(const String & raw_name, const String & raw_dir)
{
    String name = raw_name;
    int slash = max(name.lastIndexOf('/'), name.lastIndexOf('\\'));
    if (slash != -1) {
        name = name.substring(slash + 1);
    }
    name = octoClean(name, false);
    while (name.length() > 0 && name[name.length() - 1] == '.') {
        name.remove(name.length() - 1);
    }
    if (name.length() == 0) {
        name = "upload.gcode";
    }
    String dir = raw_dir;
    dir.replace("\\", "/");
    dir = octoClean(dir, true);
    while (dir.indexOf("//") != -1) {
        dir.replace("//", "/");
    }
    while (dir.startsWith("/")) {
        dir.remove(0, 1);
    }
    while (dir.endsWith("/")) {
        dir.remove(dir.length() - 1);
    }
    if (dir.indexOf("..") != -1 || dir.length() > 40) {
        dir = "";
    }
    String prefix = dir.length() ? ("/" + dir + "/") : "/";
    int budget = OCTO_MAX_PATH - (int)prefix.length();
    if (budget < 12) {
        budget = 12;
    }
    if ((int)name.length() > budget) {
        //keep the extension
        int dot = name.lastIndexOf('.');
        String ext = (dot > 0 && (int)name.length() - dot <= 8) ? name.substring(dot) : "";
        name = name.substring(0, budget - ext.length()) + ext;
    }
    return prefix + name;
}

//GET /api/version: OrcaSlicer checks "api" exists and "text" starts with "OctoPrint"
void HTTP_Server::handleOctoVersion ()
{
    _webserver->sendHeader("Cache-Control","no-cache");
    _webserver->send (200, "application/json", "{\"api\":\"0.1\",\"server\":\"1.9.0\",\"text\":\"OctoPrint 1.9.0 (ESP3D TinyBee)\"}");
}

//POST /api/files/local: called when SDFileupload has finished with the file
void HTTP_Server::handleOctoUpload ()
{
    level_authenticate_type auth_level = AuthenticationService::authenticated_level();
    if (auth_level == LEVEL_GUEST) {
        _upload_status = UPLOAD_STATUS_NONE;
        _webserver->send (401, "application/json", "{\"error\":\"Wrong authentication!\"}");
        return;
    }
    if (_upload_status != UPLOAD_STATUS_SUCCESSFUL || _upload_name.length() == 0) {
        _upload_status = UPLOAD_STATUS_NONE;
        _upload_name = "";
        octoEcho("[octoprint] upload failed (see the [web] error line above)");
        _webserver->send (500, "application/json", "{\"error\":\"Upload failed\"}");
        return;
    }
    String path = _upload_name;
    String name = path.substring(path.lastIndexOf('/') + 1);
    bool print = _webserver->hasArg ("print") && _webserver->arg ("print") == "true";
    _upload_status = UPLOAD_STATUS_NONE;
    _upload_name = "";
    String body = "{\"files\":{\"local\":{\"name\":\"" + name + "\",\"path\":\"" + path.substring(1) + "\",\"origin\":\"local\"}},\"done\":true}";
    _webserver->sendHeader("Cache-Control","no-cache");
    _webserver->send (201, "application/json", body.c_str());
    if (print) {
        //not sent from here: handlePendingPrint() waits until the SD is free and the file really opens
        octo_print_path = path;
        octo_print_state = OCTO_PRINT_WAIT_FREE;
        octo_print_tries = 0;
        octo_print_start = octo_print_time = millis();
    }
}

static void octoSendToMarlin(const String & cmd)
{
#if COMMUNICATION_PROTOCOL == SOCKET_SERIAL
    ESP3DOutput outputOnly(ESP_SOCKET_SERIAL_CLIENT);
#else
    ESP3DOutput outputOnly(ESP_SERIAL_CLIENT);
#endif //COMMUNICATION_PROTOCOL == SOCKET_SERIAL
    outputOnly.write((const uint8_t *)cmd.c_str(), cmd.length());
}

//Start the print requested with print=true, once the upload is over.
//Right after the upload, the SD can still be taken by other web requests (they release
//the card in Marlin), so M23 is only sent while the SD is free and M24 only when Marlin
//really has the file open (if not, M23 is sent again, up to 3 times).
void HTTP_Server::handlePendingPrint ()
{
    if (octo_print_state == OCTO_PRINT_IDLE) {
        return;
    }
    const uint32_t now = millis();
#if defined(ESP3DLIB_ENV) && SD_DEVICE_CONNECTION == ESP_SHARED_SD
    const bool sd_free = !ESP_SD::isEnabled() && card.isMounted();
#else
    const bool sd_free = true;
#endif
    if (now - octo_print_start > 20000) {
        octoEcho("[octoprint] print not started: SD busy");
        octo_print_state = OCTO_PRINT_IDLE;
        return;
    }
    if (octo_print_state == OCTO_PRINT_WAIT_FREE) {
        if (!sd_free) {
            octo_print_time = now;
        } else if (now - octo_print_time >= 500) {
            octoSendToMarlin("M23 " + octo_print_path + "\n");
            octo_print_tries++;
            octo_print_state = OCTO_PRINT_WAIT_OPEN;
            octo_print_time = now;
        }
    } else {
#if defined(ESP3DLIB_ENV)
        if (IS_SD_FILE_OPEN()) {
            octoSendToMarlin("M24\n");
            octo_print_state = OCTO_PRINT_IDLE;
        } else
#endif
            if (!sd_free) {
                octo_print_state = OCTO_PRINT_WAIT_FREE;
                octo_print_time = now;
            } else if (now - octo_print_time > 2500) {
                if (octo_print_tries < 3) {
                    octo_print_state = OCTO_PRINT_WAIT_FREE;
                    octo_print_time = now;
                } else {
                    octoEcho("[octoprint] print not started: Marlin could not open " + octo_print_path);
                    octo_print_state = OCTO_PRINT_IDLE;
                }
            }
    }
}

#endif //HTTP_FEATURE && SD_DEVICE
