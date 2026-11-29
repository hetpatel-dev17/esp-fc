#pragma once

#ifdef ESPFC_OCEANLABZ_FIELD
namespace Espfc {
class Model;

namespace Field {
void begin();
void update(const Model& model);
bool inhibitsArming();
}
}
#endif
