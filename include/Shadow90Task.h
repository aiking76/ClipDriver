#pragma once

// Diagnostic only: this task has no motor output interface.
bool Shadow90Task_Start();
void Shadow90Task_Publish(float jointDeg, bool sampleAccepted, bool feedbackHealthy);
