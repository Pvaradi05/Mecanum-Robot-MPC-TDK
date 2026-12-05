# TwistPI task: későbbi ötletek (2026-11-25)

A `Mecanum-Tracking-TwistPI-v0` (valós robotra készülő task: testsebesség → IK → az XM430 saját sebesség-PI-je →
nyomaték, +139 g akku, ‖v‖ ≤ 0.18 m/s, a 7 mm-es pozíciókernel nélkül, nyomaték- és action-rate büntetéssel) első
változatához felírt, még meg nem csinált változtatások. Az első tanítás (`twist_pi_seed0`) ezek nélkül fut.

## Ami a mostani változatban becslés

| Mi | Érték | Hol |
|---|---|---|
| PI P-erősítés | Kp = 0.1 Nm·s/rad (a Dynamixel gyári Velocity P Gain 100 átszámolva kb. 0.11) | `own_mecanum.WHEEL_PI_P_GAIN` |
| PI I-erősítés | Ki = 2.0 Nm/rad (saját becslés: csillapítás kb. 1.2, Kp/Ki = 50 ms) | `own_mecanum.WHEEL_PI_I_GAIN` |
| Armature | 9e-4 kg·m² (a régi sebességhurok stabilitásához választva) | `own_mecanum.WHEEL_ARMATURE` |
| Akku helye | pontszerű tömeg a base_link súlypontjában | `assets/robots/own_mecanum/robot_measured_battery.urdf` |
| Action-rate súly | −0.25 (első tipp) | `TWIST_ACTION_RATE_WEIGHT` |
| A 0.18 m/s értelmezése | a policy által kiadható ‖(vx, vy)‖ korlátja; a referenciák maradtak 0.1 m/s-on (a curriculum tetején 0.12) | `TWIST_MAX_LIN_SPEED` |

## Ötletek, nagyjából fontossági sorrendben

### 1. A PI kimenete PWM (feszültség) legyen, ne nyomaték
A valós Dynamixel sebesség módban a PI kimenete PWM, és a motor nyomatéka ebből
τ = τ_s · (u − ω/ω₀) (u ∈ [−1, 1], τ_s = 3.0 Nm, ω₀ = 8.06 rad/s). A visszahatás (back-EMF) így beépített,
τ_s/ω₀ = 0.37 Nm·s/rad csillapítást ad, ami kb. 4× a Kp, tehát más a tranziens, mint a mostani „PI → nyomaték”
modellnél (ott a nyomaték–fordulat görbe csak korlátként jelenik meg). Kevés kód: az `XM430VelocityPI.compute`-ban
a PI kimenetét PWM-ként kell értelmezni. Armature nélkül explicit integrálásnál ez instabil lenne
(d·dt/J ≫ 2), az armature-rel kb. 1.1, tehát rendben van.

### 2. Rendszeridentifikáció egy kerék ugrásválaszából
- Kp, Ki SI-ben, és a forgórész áttételen keresztül jelentkező tehetetlensége (armature). Az XM430-W210 áttétele
  212.6 : 1, ezért egy kis forgórész-tehetetlenség is nagy lehet a keréken.
- Az armature különösen számít: elinduláskor a nyomatékcsúcsot (és így a nyomaték-büntetést) főleg ez határozza
  meg. A smoke testben álló helyzetből 0.18 m/s-ra ugorva az 50 ms-os átlag Σ τ² = 0.2 Nm² volt, ami −0.83
  jutalom egy lépésben.
- A valós robotra ugyanazokat a Dynamixel-regiszterértékeket (Velocity P/I Gain) kell beírni, amikkel
  identifikáltunk.

### 3. Akkufeszültség
A nyomaték–fordulat görbe 12 V-ra szól. Egy 3S LiPo 11.1–12.6 V-ot ad, ezzel a no-load sebesség és a
nyomaték kb. ±5 %-ot mozog. Randomizálnám a `velocity_limit`-et és a `saturation_effort`-ot.

### 4. Aktuátor-randomizálás
A PI erősítéseket (Kp, Ki) és az armature-t ±20 %-kal randomizálnám (startup event), amíg nincs
identifikálva.

### 5. Késleltetés
A valós láncban (U2D2 / USB, a Dynamixel olvasása és írása) a policy lépéséhez képest kb. 1 lépés körüli
késleltetés lehet. Akciókésleltetést randomizálnék (0–1 lépés).

### 6. A megfigyelések forrása a valós roboton
- A `base_vel` (testsebesség) honnan jön majd: kerék-odometriából (akkor csúszáskor hibás) vagy mocapből
  (akkor zajos és késik)? Ehhez kellene igazítani a megfigyelési zajt.
- A kerékszögsebesség (Dynamixel Present Velocity) is mehetne a megfigyelésbe: a PI állapotáról ad információt.

### 7. Exploráció a büntetések mellett
Az első iterációkban a nyomaték-büntetés kb. akkora volt, mint a durva pozíciókernel (2 iterációs próba:
−0.068 vs +0.070). Ha a policy megtanulna egy helyben állni, akkor:
- a nyomaték- és action-rate súlyokat fokozatosan vezetném be (curriculum), vagy
- az `init_noise_std`-t 0.5-ről 0.3-ra venném le (0.5 egység = 0.09 m/s szórás minden lépésben, ami nagy
  PI-tranzienseket kelt).

### 8. Mellékes, régi hiba a tanító referenciákban
A `refs/train_own/train_017_tangent.csv` 9224. mintájánál az irány 56°-kal eltér a haladási iránytól
(testkoordinátában vx = 0.055, vy = 0.083 m/s egy „tangent” fájlban). Ott 1× sebességen kb. 8 rad/s
kerékszögsebesség kell, a curriculum tetején (1.2×) ez a motor no-load sebessége fölött van, tehát
megvalósíthatatlan. Érdemes megnézni, hány fájlban van ilyen, és a generátor
(`scripts/tools/gen_training_trajectories.py`) honnan hozza.

## Megfigyelés a smoke testből (nem feltétlenül hiba)
Álló helyzetben a négy kerék PI-integrátora a görgőkön keresztül „feszül egymásnak” (a mecanum IK nulltere,
kerékminta [−, −, +, +]): 0.02–0.06 Nm, korlátos, nem fut el. Ki = 0-val eltűnik (cserébe kb. 1 % állandósult
sebességhiba). A −4-es súllyal legfeljebb kb. 0.04 / lépés büntetés, amit a policy nem tud befolyásolni. Valós
robotnál a független kerék-PI-k ugyanígy viselkedhetnek.
