// Toolchain check: blinks the user LED and opens USB CDC. No motor outputs.
#include "ClearCore.h"

int main() {
    ConnectorUsb.Mode(Connector::USB_CDC);
    ConnectorUsb.PortOpen();
    while (true) {
        ConnectorLed.State(!ConnectorLed.State());
        Delay_ms(250);
    }
}
