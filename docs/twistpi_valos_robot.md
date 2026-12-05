# TwistPI policy a valós roboton

Policy: `twist_pi_seed0` (`Mecanum-Tracking-TwistPI-v0`, 239. iteráció, 2026-11-25).
A policy testsebességet ad ki, ebből mecanum IK-val négy kerékszögsebesség-alapjel lesz, és ezeket az
XM430-ak saját sebesség-PI-je követi.

| Fájl | Mi ez |
|---|---|
| `model_239.pt` | Az RSL-RL checkpoint: actor + critic + optimizer. Csak az `actor_state_dict` kell belőle. |
| `policy.pt` | TorchScript export (`scripts/tools/export_policy.py`), benne a megfigyelés-normalizálással. Bemenet `(1, 83)`, kimenet `(1, 3)`. Ezt a legegyszerűbb használni. |
| `policy.onnx` | Ugyanez ONNX-ben (onnxruntime-hoz, ha a roboton nincs torch). |

A három fájl ugyanazt számolja. A legnagyobb eltérés a checkpointból kézzel számolt értékhez képest 3e-7.

## 1. Időzítés

- **20 Hz**: a policy 0.05 s-onként egyszer fut. Az akciót a következő 0.05 s-ig tartani kell.
- A szimulációban egy lépés így megy:
  1. mérés a t időpontban,
  2. megfigyelés a t-beli állapotból és referenciából,
  3. akció,
  4. az akció rögtön érvényes a [t, t + 0.05] szakaszon.

  Késleltetés **nem volt** a tanításban, ezért a mérés és a Goal Velocity kiírása közötti időt minél kisebbre kell
  venni (lásd a 6. pontot).
- A referencia órája lépésenként 0.05 s-ot halad. Ha a valós ciklus csúszik, akkor a mérés tényleges idejével
  mintavételezd a referenciát, ne a lépésszámmal.

## 2. Koordináták, jelölések

- **Világ:** síkbeli (x, y), ψ = yaw. Az óramutatóval ellentétes irány pozitív, felülről nézve, z felfelé.
- **Robot:** x előre, y balra.
- **A követett pont a base_link origója:** felülnézetben a négy kerék által kifeszített téglalap közepe. A
  kerékcsuklók ehhez képest (±0.064, ±0.1526) m-re vannak. Ez nem a tömegközéppont.
  - Ha a mocap rigid body origója máshol van, át kell számolni:
    - pozíció: p_C = p_M + R(ψ)·r_MC,
    - sebesség: v_C = v_M + ψ̇ × r_MC.
- **Kerekek sorrendje mindenhol FL, FR, RL, RR** (bal első, jobb első, bal hátsó, jobb hátsó). Pozitív
  kerékszögsebesség = a kerék előre gördül.

## 3. Megfigyelés: 83 float, ebben a sorrendben

Nyers SI-értékek (m, rad, m/s, rad/s), külön skálázás nélkül. A normalizálás a hálóban van, a `policy.pt` és a
`policy.onnx` is tartalmazza.

| Index | Tartalom |
|---|---|
| `0 … 76` | Referencia-előnézet: 11 pont × 7 érték, pontonként egymás után. Az i. pont (i = 0…10) a `7i … 7i+6` indexeken van, a t + 0.05·i időpontbeli referencia. i = 0 a mostani referenciapont, 1…10 az előretekintés (0.5 s). |
| `77 … 79` | A robot sebessége: `vx_b, vy_b, ψ̇`. |
| `80 … 82` | Az **előző lépés nyers akciója** (a háló kimenete vágás és skálázás nélkül). Induláskor 0. |

Egy referenciapont 7 értéke, ahol (x, y, ψ) a robot és (X_r, Y_r, θ_r, vx_r, vy_r, ω_r) a referencia:

| # | Érték | Képlet |
|---|---|---|
| 0 | `dx_b` | cos ψ·(X_r − x) + sin ψ·(Y_r − y) |
| 1 | `dy_b` | −sin ψ·(X_r − x) + cos ψ·(Y_r − y) |
| 2 | `sin dθ` | dθ = wrap(θ_r − ψ) |
| 3 | `cos dθ` | |
| 4 | `vx_ref_b` | cos dθ·vx_r − sin dθ·vy_r |
| 5 | `vy_ref_b` | sin dθ·vx_r + cos dθ·vy_r |
| 6 | `ω_ref` | ω_r, változatlanul |

- **A referencia (vx_r, vy_r, ω_r) a referencia-póz saját testkoordinátáiban adott**, ahogy a CSV-ben áll. A
  megfigyelésben dθ-val elforgatva a robot testkoordinátáiba kerül.
- **`vx_b, vy_b`:** a base_link origó sebessége a robot irányához kötött síkbeli keretben:
  - vx_b = cos ψ·ẋ + sin ψ·ẏ,
  - vy_b = −sin ψ·ẋ + cos ψ·ẏ.

  **`ψ̇`:** a yaw szögsebesség.

**A tanításban használt megfigyelési zaj** (egyenletes eloszlású, minden lépésben). Ennyi mérési zajt tűr biztosan:

| Mire | Zaj |
|---|---|
| A 77 referencia-érték | ±5 mm (ill. ±0.005 a sin/cos-on és a sebességeken) |
| `vx_b, vy_b, ψ̇` | ±0.01 m/s, rad/s |

A mocapből deriválással kapott sebességet ezért szűrni kell, hogy a szórása ennél kisebb legyen.

## 4. Akció: 3 float → 4 kerékalapjel

A háló kimenete a = (a_vx, a_vy, a_ω). Determinisztikusan kell használni: a kimenet maga a Gauss-eloszlás
várható értéke, nem kell belőle mintavételezni. Ebből:

1. Vágás és skálázás: v = clip(a, −1, 1) · (0.18 m/s, 0.18 m/s, 1.2 rad/s), azaz (vx, vy, ωz) testkoordinátában.
2. Ha ‖(vx, vy)‖ > 0.18 m/s, akkor (vx, vy)-t az irányát megtartva 0.18-ra csökkenteni.
3. Inverz kinematika, r = 0.03028 m, k = lx + ly = 0.064 + 0.1526 = 0.2166 m:
   - ω_FL = (vx − vy − k·ωz) / r
   - ω_FR = (vx + vy + k·ωz) / r
   - ω_RL = (vx + vy − k·ωz) / r
   - ω_RR = (vx − vy + k·ωz) / r
4. Ha max |ω_i| > 8.06 rad/s (a motor üresjárati fordulata 12 V-on), akkor **mind a négyet ugyanazzal az
   arányszámmal** csökkenteni. Így az irány megmarad, csak lassabb lesz.
5. A négy érték megy Goal Velocity-ként a motorokba (6. pont).

A következő lépés megfigyelésébe a **nyers `a`** kerül (`80 … 82`), nem a vágott vagy skálázott érték.

Ha szükség van rá, az ellenőrzéshez a direkt kinematika a kerékszögsebességekből (például odometriához):
- vx = r/4·(ω_FL + ω_FR + ω_RL + ω_RR)
- vy = r/4·(−ω_FL + ω_FR + ω_RL − ω_RR)
- ωz = r/(4k)·(−ω_FL + ω_FR − ω_RL + ω_RR)

## 5. Referenciakód

Ez a kód numpy-ban és torch-ban ugyanazt számolja, mint a szimulációs env. Ellenőrizve: a
`Mecanum-Tracking-TwistPI-Eval-v0` env körpályáján lépésenként összevetettem a megfigyelést és a
kerékalapjeleket. Az eredményeket a 9. pont tartalmazza.

```python
import numpy as np

DT, K = 0.05, 10                       # policy period [s], look-ahead points (+ the current one = 11)
SCALE = np.array([0.18, 0.18, 1.2])    # action unit -> vx [m/s], vy [m/s], wz [rad/s]
V_MAX, W_MAX = 0.18, 8.06              # planar speed limit [m/s], wheel speed limit [rad/s]
R, LXY = 0.03028, 0.064 + 0.1526       # wheel radius, lx + ly [m]


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class Reference:
    """CSV with a header row: t, X, Y, theta, vx, vy, omega [, ignored extra columns]; uniform sampling;
    (vx, vy, omega) are body-frame velocities of the reference pose. The start pose of the trajectory is placed
    on the robot's pose at the start (pose0 = (x, y, psi) in the world), as in the simulation; with
    pose0 = (X0, Y0, theta0) of the file's first row the file's own coordinates are used as world coordinates.
    loop=True: closed curve (its last row = first row), wraps around; False: holds the last row at the end."""

    def __init__(self, path, pose0, loop=False):
        tab = np.loadtxt(path, delimiter=",", skiprows=1)[:, :7]
        self.tab, self.loop = tab, loop
        self.dt = (tab[-1, 0] - tab[0, 0]) / (len(tab) - 1)
        X, Y, th = tab[0, 1:4]
        self.a_yaw = wrap(pose0[2] - th)
        c, s = np.cos(self.a_yaw), np.sin(self.a_yaw)
        self.a_xy = np.array([pose0[0] - (c * X - s * Y), pose0[1] - (s * X + c * Y)])

    def rows(self, t, s=1.0):
        """(K+1, 6) world-frame rows (X, Y, theta, vx, vy, omega) at the times t, t + DT, ..., t + K*DT [s since
        the start]. s: speed factor (the training curriculum covered 0.5 ... 1.2): the reference runs s times
        faster, its velocities are s times larger."""
        n = len(self.tab)
        q = s * (t + DT * np.arange(K + 1)) / self.dt
        q = np.remainder(q, n - 1) if self.loop else np.clip(q, 0, n - 1)
        i0 = np.minimum(np.floor(q).astype(int), n - 1)
        i1 = np.minimum(i0 + 1, n - 1)
        w = q - i0
        r0, r1 = self.tab[i0, 1:7], self.tab[i1, 1:7]
        out = r0 + w[:, None] * (r1 - r0)
        out[:, 2] = wrap(r0[:, 2] + w * wrap(r1[:, 2] - r0[:, 2]))
        out[:, 3:6] *= s
        c, sn = np.cos(self.a_yaw), np.sin(self.a_yaw)
        X, Y = out[:, 0].copy(), out[:, 1].copy()
        out[:, 0] = self.a_xy[0] + c * X - sn * Y
        out[:, 1] = self.a_xy[1] + sn * X + c * Y
        out[:, 2] = wrap(out[:, 2] + self.a_yaw)
        return out


def build_obs(ref_rows, x, y, psi, v_body, last_action):
    """ref_rows: Reference.rows(t); (x, y, psi): world pose of the base_link origin; v_body = (vx, vy, psi_dot) of
    the base_link origin, (vx, vy) in the robot's heading frame; last_action: the previous RAW policy output."""
    c, s = np.cos(psi), np.sin(psi)
    dx, dy = ref_rows[:, 0] - x, ref_rows[:, 1] - y
    dth = wrap(ref_rows[:, 2] - psi)
    cd, sd = np.cos(dth), np.sin(dth)
    vx, vy = ref_rows[:, 3], ref_rows[:, 4]
    pts = np.stack([c * dx + s * dy, -s * dx + c * dy, sd, cd, cd * vx - sd * vy, sd * vx + cd * vy, ref_rows[:, 5]], 1)
    return np.concatenate([pts.ravel(), v_body, last_action]).astype(np.float32)  # (83,)


def action_to_wheels(a):
    """RAW policy output (3,) -> wheel speed setpoints [rad/s] (FL, FR, RL, RR; + = rolls forward), and the
    body twist (vx, vy, wz) they realise."""
    v = np.clip(a, -1.0, 1.0) * SCALE
    sp = np.hypot(v[0], v[1])
    if sp > V_MAX:
        v[:2] *= V_MAX / sp
    vx, vy, wz = v
    w = np.array([vx - vy - LXY * wz, vx + vy + LXY * wz, vx + vy - LXY * wz, vx - vy + LXY * wz]) / R
    peak = np.abs(w).max()
    if peak > W_MAX:
        w *= W_MAX / peak
        v *= W_MAX / peak
    return w, v


def load_policy_numpy(checkpoint):
    """The policy straight from model_239.pt (torch only for loading; the weights could also be saved to .npz)."""
    import torch

    sd = {k: v.numpy() for k, v in torch.load(checkpoint, map_location="cpu", weights_only=True)["actor_state_dict"].items()}
    mean, std = sd["obs_normalizer._mean"][0], sd["obs_normalizer._std"][0]
    layers = [(sd[f"mlp.{i}.weight"], sd[f"mlp.{i}.bias"]) for i in (0, 2, 4, 6)]  # 83-256-128-64-3

    def policy(obs):
        h = (obs - mean) / (std + 1e-2)  # rsl_rl EmpiricalNormalization, eps = 0.01
        for j, (W, b) in enumerate(layers):
            h = h @ W.T + b
            if j < 3:
                h = np.where(h > 0, h, np.expm1(h))  # ELU
        return h

    return policy
```

A vezérlési ciklus vázlata (a `read_state` és a `send_goal_velocity` a robot oldali kód):

```python
import time
import torch

policy = torch.jit.load("policy.pt").eval()       # or: policy = load_policy_numpy("model_239.pt")
x, y, psi, v_body = read_state()                   # mocap (+ filtered velocity), see section 3
ref = Reference("circle.csv", pose0=(x, y, psi))
last_a = np.zeros(3, np.float32)
t0 = time.monotonic()
k = 0
while running:
    x, y, psi, v_body = read_state()
    t = time.monotonic() - t0                       # time of THIS measurement
    obs = build_obs(ref.rows(t), x, y, psi, v_body, last_a)
    with torch.no_grad():
        a = policy(torch.from_numpy(obs)[None])[0].numpy()
    w, _ = action_to_wheels(a)
    send_goal_velocity(w)                           # rad/s -> Dynamixel units, motor signs (section 6)
    last_a = a                                      # the RAW output
    k += 1
    time.sleep(max(0.0, t0 + k * DT - time.monotonic()))
```

## 6. A Dynamixel (XM430-W210) beállításai

| Regiszter (cím) | Érték | Miért |
|---|---|---|
| Operating Mode (11) | 1 = Velocity Control | A szimulációban is a motor saját sebesség-PI-je követi az alapjelet. Csak Torque Enable = 0 mellett írható. |
| Goal Velocity (104) | round(ω · 60 / (2π · 0.229)) ≈ ω · 41.70 | Egysége 0.229 rpm. 8.06 rad/s ≈ 336. |
| Velocity Limit (44) | ≥ 336, vagy a Goal Velocity-t vágd erre | Ennél nagyobb Goal Velocity-t a motor elutasítja. A gyári értéket nézd meg. Ha kisebb, a kód `W_MAX`-ját is ehhez kell igazítani (érték / 41.70 rad/s). |
| Profile Acceleration (108) | 0 (korlátlan) | A szimulációban az alapjel lépcsősen vált, nem volt rámpa. A simaságot az action-rate büntetés adja. |
| Velocity P / I Gain (78 / 76) | Első körben gyári | A szimuláció Kp ≈ 0.1 Nm·s/rad-ot feltételezett, ez nagyjából a gyári P = 100. Ki = 2.0 Nm/rad saját becslés, ezt még nem tudom regiszterértékre átszámolni (`docs/twistpi_otletek.md`, 1–2. pont). |
| Drive Mode (10), bit 0 | Kerekenként úgy, hogy + = előre gördül | A bal és a jobb oldali motor tükrözve van szerelve. A szimulációban mind a négy előjel +1. Szoftveres előjellel is megoldható. |

**Késleltetés:**
- Mind a négy motort egy GroupSyncWrite-tal írd, és egy GroupSyncReaddel olvasd.
- A baud legyen legalább 1 Mbps.
- Linuxon az FTDI (U2D2) latency timert állítsd 1 ms-ra: `echo 1 | sudo tee /sys/bus/usb-serial/devices/ttyUSB0/latency_timer`. Gyárilag 16 ms, és ez a lépés harmadát elvinné.

**Ellenőrzés felemelt kerekekkel, a padlóra tétel előtt.** Ehhez a policyt nem kell futtatni, csak az
`action_to_wheels`-t:

| Akció | Várt viselkedés |
|---|---|
| a = (0.5, 0, 0) | Mind a négy kerék előre gördül, kb. 3 rad/s-mal. |
| a = (0, 0.5, 0) | A robot a padlón balra menne. A kerekek: FL hátra, FR előre, RL előre, RR hátra. |
| a = (0, 0, 0.5) | Balra forog (felülről nézve az óramutatóval ellentétesen). A kerekek: FL és RL hátra, FR és RR előre. |

Ha a robot rossz irányba oldalaz, akkor a görgők a szimulációhoz képest tükrösen állnak (X helyett O
elrendezés). Ez egy előjelcserével nem javítható, mert az IK forgási tagja is megváltozik. Ilyenkor szólj.

## 7. Amit a policy a tanításból ismer, és amit nem

**Amit ismer:**
- **Robot:** 2.273 kg (a 139 g-os akkuval). A base_link tömege ×0.8–1.2-szeresen, a súrlódás 0.4–1.1 között
  randomizálva.
- **Referenciák:** a `refs/train_own` görbéi (állandó és érintőirányú heading).
  - Névleges sebesség 0.1 m/s. A curriculum 0.05–0.12 m/s között futtatta (`s` = 0.5–1.2).
  - Yaw-sebesség legfeljebb kb. 1 rad/s.
  - A valós roboton `s` = 1 a névleges. Óvatos első próbához `s` = 0.5 is a tanítás része volt.
- **Kezdeti hiba:** legfeljebb 0.4 m és ±180°. Ennél messzebbről nem érdemes indítani.
- **A szimulációban elért pontosság** a kör pályán (0.75 m sugár, 0.1 m/s), megfigyelési zajjal:
  - átlagos pozícióhiba 6.9 mm, legnagyobb 12.5 mm.
  - A 7 mm-es pozíciókernel szándékosan ki lett véve, ezért ez gyengébb a korábbi nyomatékos policynál.

**Amit nem ismer** (részletesen: `docs/twistpi_otletek.md`):
- **Késleltetés.** Ha a roboton lengés vagy rángatás jelentkezik, ez az első gyanúsított.
- **A valós PI.** A szimulációs PI nyomatékot ad ki, és az erősítései becsültek. A valódi Dynamixel PI PWM-et ad
  ki, back-EMF-fel.
- **Akkufeszültség.** 11.1–12.6 V között a nyomaték és a no-load fordulat kb. ±5 %-ot változik.
- **Pose-forrás.** A tanítás tökéletes pozíciót feltételezett, csak ±5 mm zajjal. Ha a pozíció
  kerékodometriából jön, az csúszáskor elmászik.

**Álló helyzetben** a négy kerék PI-integrátora a görgőkön keresztül kicsit „feszül egymásnak” (0.02–0.06 Nm a
szimulációban). Ez a valós robotnál is előfordulhat, ártalmatlan.

## 8. Biztonság

- **Vészleállás:** Goal Velocity = 0 mind a négyre, vagy Torque Enable = 0.
- **Szoftveres leállás**, ha:
  - a mocap kiesik vagy elavul (> 0.1 s),
  - |dx, dy| a mostani referenciaponttól > 0.5 m,
  - az akcióban NaN van,
  - a ciklus többször egymás után 2 × DT-nél tovább tart.
- **Az első menet:** `s` = 0.5, rövid, sima görbe (például a kör), a robot a referencia kezdőpontjában álljon.

## 9. Ellenőrzés a szimulációban (2026-11-26)

A fenti kódot (az első `python` blokkot, változtatás nélkül) futtattam lépésenként a
`Mecanum-Tracking-TwistPI-Eval-v0` env körpályáján (`refs/test_shapes/circle.csv`), megfigyelési zaj nélkül.

- A robot állapotát az envből olvasta, a referencia a CSV-ből jött, és a robotot a kód saját akciója hajtotta.
- 400 lépés, azaz 20 s.
- Script: `scripts/tools/check_deploy_twist_pi.py`.

| Mit vetettem össze | Legnagyobb eltérés |
|---|---|
| Megfigyelés: referencia-előnézet / sebesség / előző akció | 1.2e-7 / 7e-9 / 0 |
| Akció (`policy.pt`: a kód megfigyeléséből vs. az env megfigyeléséből) | 4e-7 |
| `load_policy_numpy("model_239.pt")` vs. `policy.pt` | 8e-8 |
| Kerékalapjelek (`action_to_wheels` vs. az env joint velocity targetje) | 1e-6 rad/s |

A kerékalapjeleknél az utolsó lépés kimaradt az összevetésből: ott a 20 s-os time-out miatt az env resetelt, és
lenullázta az alapjeleket.

Pozícióhiba eközben: átlag 4.9 mm, legnagyobb 9.1 mm.
