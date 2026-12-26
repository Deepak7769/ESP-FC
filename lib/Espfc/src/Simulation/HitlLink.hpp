#pragma once

#if defined(ESPFC_HITL)

namespace Espfc {

class Espfc;

namespace Simulation {

void beginLink();
void pollLink(Espfc& controller);

} // namespace Simulation
} // namespace Espfc

#endif
