/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "IcePilotLED.h"

#if AP_NOTIFY_ICEPILOT_LED_ENABLED

#include <AP_IcePilot/AP_IcePilot.h>

bool IcePilotLED::init()
{
    return AP::icepilot().present();
}

bool IcePilotLED::hw_set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    AP::icepilot().set_rgb(r != 0, g != 0, b != 0);
    return true;
}

#endif // AP_NOTIFY_ICEPILOT_LED_ENABLED
