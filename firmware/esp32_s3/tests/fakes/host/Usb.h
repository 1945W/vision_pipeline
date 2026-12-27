#pragma once

class USB {
 public:
  int Init() { return 0; }
  void Task() { ++tasks; }

  unsigned tasks = 0;
};

#include "../USB.h"
