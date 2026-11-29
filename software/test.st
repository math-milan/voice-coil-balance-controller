
iState : UINT; // Zustandsvariable des Zustandsautomaten
ProgStart : BOOL; // Zum Starten des Programms
bPower : BOOL; // Zum Freischalten der Achse
bGoLeft : BOOL; // Variable für die Bewegung nach links
bGoRight : BOOL; // Variable für die Bewegung nach rechts
bForward : BOOL; // Zum Verfahren des Förderbandes nach vorne
bBackwards : BOOL; // Zum Verfahren des Förderbandes nach hinten
bExit : BOOL; // Für das Beenden des Programmes
bHome : BOOL;


SWITCH iState OF
    0:
        IF ProgStart THEN
            iState := 1; // Programm starten
        END_IF
    10:
        bPower := TRUE; // Achse freischalten

        iState := 20; // Warten auf Bewegungseingabe

    20:
        IF (bGoLeft = TRUE) AND (LimitSwitchLeft = FALSE) THEN
            iState := 30; // Bewegung nach links
        END_IF

        IF (bGoRight = TRUE) AND (LimitSwitchRight = FALSE) THEN
            iState := 60; // Bewegung nach rechts
        END_IF

        IF (bExit = TRUE) THEN
            bPower := FALSE; // Achse sperren
            iState := 10; // Programm beenden

    30:
        bForward := TRUE; // Förderband nach vorne bewegen

        iState := 40;

    40: 

        fbJog(
            Axis := GVL.LinAchse,
            JogForward := bForward,
            JogBackwards := bBackwards,
            Mode := MC_JOGMODE_CONTINOUS,
            Velocity := 20,
            Acceleration := 1000,
            Deceleration := 1000,
            Jerk := 5000
        );

        if LimitSwitchLeft = TRUE THEN
            bForward := FALSE; // Bewegung stoppen
            iState := 40; // Zurück zum Warten auf Bewegungseingabe

    50:
        fbJog(
            Axis := GVL.LinAchse,
            JogForward := bForward,
            JogBackwards := bBackwards,
            Mode := MC_JOGMODE_CONTINOUS,
            Velocity := 20,
            Acceleration := 1000,
            Deceleration := 1000,
            Jerk := 5000
        );

        iState := 20; // Zurück zum Warten auf Bewegungseingabe

