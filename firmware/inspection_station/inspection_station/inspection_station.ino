#include <DHT.h>
#include <math.h>
DHT dht(5, DHT22);  // GPIO5 = D1 on NodeMCU/D1 mini
String line;
float tempC=NAN, humidity=NAN;
bool valid=false;
unsigned long attempted=0, sampled=0;

void handle(String s) {
  s.trim();
  if (!s.startsWith("READ,")) {
    Serial.println("ERROR,0,UNKNOWN_COMMAND"); return;
  }
  String id=s.substring(5);
  if (id.length()==0 || id.length()>12) return;
  for (unsigned int i=0;i<id.length();i++)
    if (!isDigit(id[i])) return;
  unsigned long age=millis()-sampled;
  if (!valid || age>5000) {
    Serial.println("ERROR,"+id+",SENSOR_INVALID"); return;
  }
  Serial.print("DATA,"+id+",");
  Serial.print(tempC,2); Serial.print(",");
  Serial.print(humidity,2); Serial.print(",");
  Serial.println(age);
}

void setup() {
  Serial.begin(115200); dht.begin(); line.reserve(96);
}
void loop() {
  if (millis()-attempted>=2500) {
    attempted=millis();
    float h=dht.readHumidity(), t=dht.readTemperature();
    valid=!isnan(h) && !isnan(t);
    if (valid) {tempC=t; humidity=h; sampled=millis();}
  }
  while (Serial.available()) {
    char c=Serial.read();
    if (c=='\n') {handle(line); line="";}
    else if (c!='\r') {
      if (line.length()<95) line+=c;
      else {line=""; Serial.println("ERROR,0,OVERFLOW");}
    }
    yield();
  }
  delay(1);  // Let ESP8266 background tasks run.
}
