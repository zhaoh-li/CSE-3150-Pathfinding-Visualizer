#pragma once

namespace pf {

// Owns everything and connects every part. Members are added in the week (and part) they're used.
class App {
public:
    void run();                                    // W1  open the window, loop until closed
private:
    void handleInput();                            // W1
    void update();                                 // W1
    void draw();                                   // W1
};

}
