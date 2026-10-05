# KeySeq Architecture

KeySeq consists of five major software subsystems:

1. MT-240 scan synchronization
2. Row injection and frame output
3. Frame renderer
4. DX7 keyboard scanner
5. Sequencer
6. Menu / user interface

## Signal flow

DX7 Keyboard ----\
                  \
                   > Note State -> Frame Renderer -> MT-240 Row Injection
                  /
Sequencer -------/