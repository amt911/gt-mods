# Texturas HD para Gran Turismo (PSP) — guía

Cómo mejorar las texturas del juego poco a poco, probarlas y publicarlas en las releases de `gt-mods`.

**Formato:** el de los packs de texturas de PPSSPP. Sirve ya con el juego original en PPSSPP.
**Turismo PC:** todavía no carga texturas. El cargador previsto leerá este mismo formato y los mismos nombres
de archivo, así que el trabajo hecho ahora no se pierde. Necesita su propia spec en `gran-turismo-decomp`.

## 1. Preparar PPSSPP (una sola vez, antes de volcar nada)

1. Abre el juego en PPSSPP (versión 1.15 o más nueva).
2. Crea el `textures.ini`. En el juego, pulsa ESC y ve a
   **Settings → Tools → Developer Tools → Texture Replacement → Create/Open textures.ini file for your game**.
3. Deja la sección `[options]` así:

   ```ini
   [options]
   version = 1
   hash = xxh64
   ignoreAddress = true
   ```

   - **Decide esto antes del primer volcado.** El nombre de cada archivo sale del hash. Si cambias `hash` o
     `ignoreAddress` después, cambian todos los nombres y las texturas hechas dejan de cargarse.
   - `ignoreAddress = true`: GT copia texturas a direcciones distintas según la escena (FINDINGS de
     gran-turismo-decomp). Sin esta opción, la misma imagen saldría con varios nombres.
   - **No uses `reduceHash`.** GT dibuja el texto letra a letra, y `reduceHash` rompe ese caso.

**Carpeta del pack** (memstick de PPSSPP):

| Instalación | Ruta |
| --- | --- |
| Linux normal | `~/.config/ppsspp/PSP/TEXTURES/UCES01245/` |
| Linux Flatpak | `~/.var/app/org.ppsspp.PPSSPP/config/ppsspp/PSP/TEXTURES/UCES01245/` |
| Otros | `PSP/TEXTURES/UCES01245/` dentro de la carpeta del memstick de PPSSPP |

## 2. Volcar las texturas de una escena

1. Vacía la carpeta `new/` del pack, para que solo queden texturas de la escena que vas a mejorar.
2. Activa **Save textures** en Developer Tools.
3. Juega solo esa escena: un menú, un coche en el concesionario o una vuelta a un circuito.
4. Los PNG originales aparecen en `PSP/TEXTURES/UCES01245/new/`, nombrados por su hash
   (`AAAAAAAA CCCCCCCC TTTTTTTT`: dirección, paleta y datos; con `ignoreAddress` la dirección vale `00000000`).
5. Desactiva **Save textures** al terminar, porque volcar ralentiza el juego.

Para encontrar una textura concreta, ordena `new/` por fecha y míralo con un visor de miniaturas
(gThumb, nomacs o Gwenview).

Si ves la misma imagen varias veces con distinto color, el juego la dibuja con distintas paletas (CLUT).
Cada variante tiene su propio nombre y necesita su propio reemplazo.

## 3. Mejorar una textura

1. **Copia** el PNG de `new/` a la carpeta del pack (`PSP/TEXTURES/UCES01245/`) **con el mismo nombre**.
   Trabaja sobre la copia. El original de `new/` es tu referencia y nunca se publica (sección 6).
2. Amplíala y mejórala:
   - **Misma proporción:** si el original mide 128×64, haz 256×128 (2×) o 512×256 (4×).
   - **Tamaño moderado:** usa 2× o 4×, no 8×. Turismo PC quiere correr en móviles baratos y en una Raspberry Pi.
     Un pack enorme no cabe en su memoria de vídeo.
   - **Conserva el canal alfa (transparencia).** Revisa los bordes: si salen halos oscuros o claros, rellena el
     color de los píxeles transparentes con el del borde ("alpha bleed") antes de ampliar.
   - **Texto y logos:** mejor redibujarlos en vectorial (Inkscape) y exportar a PNG que ampliarlos con IA.
3. Activa **Settings → Graphics → Replace textures** y comprueba en el juego. Compara con la opción activada y
   desactivada.

### Herramientas (Linux)

| Herramienta | Para qué |
| --- | --- |
| **Upscayl** (AppImage, Flatpak o AUR `upscayl-bin`) | Ampliar con IA desde una interfaz gráfica. Usa la GPU (Vulkan). |
| **chaiNNer** | Lotes y cadenas de pasos (separar el alfa, ampliar, juntar). Admite modelos de OpenModelDB. |
| `realesrgan-ncnn-vulkan` | Lotes desde la terminal: `realesrgan-ncnn-vulkan -i entrada/ -o salida/ -s 4` |
| **OpenModelDB** (openmodeldb.info) | Modelos de ampliación, muchos pensados para texturas de juegos. Prueba varios: cada uno da otro aspecto. |
| **GIMP** o **Krita** | Retoque a mano, limpiar artefactos de la IA, alpha bleed. |
| **Inkscape** | Redibujar texto, logos y marcas viales en vectorial. |

Comprueba siempre que el alfa sobrevive a la herramienta. Si no sobrevive, sepáralo, amplíalo aparte
(bicúbico basta) y júntalo después.

### Lo que no se puede reemplazar

Algunas texturas las reescribe el juego en cada frame, así que el hash nunca se repite:

- el texto que se dibuja letra a letra;
- los vídeos (cada frame es una textura nueva);
- los reflejos y todo lo que se renderiza a textura.

Las imágenes del tamaño de la pantalla (480×272) van dentro de una textura de 512×512 con basura en la parte
que sobra. Para esas usa la sección `[hashranges]` del `textures.ini` (`dirección,512,512 = 480,272`).

### Opciones útiles del `textures.ini`

- `[hashes]` da a un hash un archivo con otro nombre o en una subcarpeta, para ordenar el pack. Varios hashes
  pueden apuntar al mismo archivo. Un nombre vacío deja esa textura sin reemplazar.
- `[filtering]` elige el filtrado por textura: `linear` (suave), `nearest` (píxel nítido) o `auto`.

```ini
[hashes]
000000002c1f0a3b9d8e7f60 = coches/logo_gt.png
00000000aabbccdd11223344 =

[filtering]
000000002c1f0a3b9d8e7f60 = linear
```

## 4. Empaquetar

PPSSPP lee un pack comprimido si se llama `textures.zip`, está en la carpeta del juego y tiene el
`textures.ini` en la raíz del zip. Empaqueta solo tus reemplazos, nunca `new/`:

```bash
cd ~/.config/ppsspp/PSP/TEXTURES/UCES01245
zip -r -X ~/gt-textures-UCES01245-0.1.0.zip . -x 'new/*' '*.zip'
unzip -l ~/gt-textures-UCES01245-0.1.0.zip | head   # textures.ini en la raíz, nada de new/
```

Para instalarlo en otra máquina, copia el zip como
`PSP/TEXTURES/UCES01245/textures.zip` y activa **Replace textures**.

## 5. Publicar en las releases de gt-mods

Las texturas van en **su propia release**, que **no** se marca como la última.

El actualizador de Turismo PC (F9) descarga `releases/latest/download/index.json`. Si una release de texturas
se convirtiera en la última, no tendría `index.json` y el actualizador dejaría de encontrar los mods.

```bash
gh release create textures-0.1.0 ~/gt-textures-UCES01245-0.1.0.zip \
  -R amt911/gt-mods --latest=false \
  --title "Texturas HD 0.1.0" \
  --notes "Pack de texturas en formato PPSSPP (UCES01245, hash xxh64, ignoreAddress). Instalar como PSP/TEXTURES/UCES01245/textures.zip."
gh release view --json tagName -R amt911/gt-mods -q .tagName   # debe seguir siendo la release de los mods
```

Cada versión nueva del pack es una release nueva (`textures-0.2.0`, …), creada con `--latest=false`.
Si prefieres que lo haga Claude, deja el zip en una carpeta y dile la versión.

## 6. Aviso legal (léelo antes de publicar)

`gt-mods` es un repositorio **público**. Todo lo que se sube a sus releases lo puede descargar cualquiera.

| Contenido | Publicar |
| --- | --- |
| Volcados originales (`new/`) | **Nunca.** Son datos de la ISO, con copyright de Polyphony Digital y Sony. |
| Originales ampliados o retocados (IA, filtros, repintado encima) | Es **obra derivada**: el copyright sigue siendo del titular. Publicarla no está permitido, aunque muchos packs así circulan tolerados. Hay riesgo de retirada (DMCA) de la release o del repositorio. |
| Logos y nombres de marcas (fabricantes, patrocinadores) | Además son **marcas registradas**: más riesgo. |
| Texturas hechas desde cero, sin píxeles del original ni logos reales | Son **tuyas**. Se pueden publicar. El nombre del archivo es solo un hash y no supone un problema. |

Si publicas un pack derivado:

- El `README.md` de este repositorio dice "Nothing game-derived lives here". Las releases de texturas rompen esa
  promesa: cámbiala o aclara que el pack es aparte.
- Una retirada por DMCA podría afectar a todo `gt-mods`, mods incluidos. Una alternativa con menos riesgo es un
  repositorio aparte solo para el pack (público o privado).

Esto es la regla general del copyright en la UE y en España, no asesoría legal.
