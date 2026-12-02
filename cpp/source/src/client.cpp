//
// Created by qwjioks on 2026/11/24.
//

#include "rosmaster/client.h"
#include "carObject.h"

namespace rosmaster {
    Controller::Controller() = default;
    Controller::~Controller() = default;

    Controller::Controller(Controller &&) noexcept = default;
    Controller &Controller::operator=(Controller &&) noexcept = default;

    bool Controller::try_connect(std::string ip, uint16_t port) {
        if (pObject != nullptr) {
            return false;
        }

        
    }
} // rosmaster