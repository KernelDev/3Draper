# Внешние источники для просмотра — референсные CAD-керны и солверы

**Статус:** помечено как «источник для просмотра»
**Дата внесения:** 2026-12-09
**Назначение:** смотреть, как те же проблемы решают другие (собственные BRep-керны на Rust, точная арифметика, USD-интероп, скетч-солверы, DXF/DWG), и переносить удачные решения в 3Draper. Описания — по README/страницам проектов на дату внесения.

## Реестр

| # | Источник | Что это | Что почерпнуть для 3Draper | Статус |
|---|----------|---------|-----------------------------|--------|
| 1 | [next.BREP.io (Rust BREP kernel)](https://github.com/mmiscool/next.BREP.io_RUST_BREP_KERNEL) | Rust-семейство из 9 крейтов: geometry, topology, surface offset, boolean, solvers, construction, blend, offset, direct editing; распознавание/реконструкция поверхностей; ECAD/PLM-функции | Сравнить декомпозицию крейтов с `draper-*` (у нас она тоже крейтовая); их `blend`/`offset` против наших fillet/shell; их surface recognition | к просмотру |
| 2 | [vcad (muni-works)](https://github.com/muni-works/vcad) | Нативное Mac-CAD с собственным BRep-керном на Rust: half-edge топология, плоскость/цилиндр/конус/сфера/тор/NURBS, булевы на точных предикатах, fillet/chamfer/shell/sweep/loft, скетч-солвер Levenberg-Marquardt, STEP AP214 импорт/экспорт, STL/GLB/DXF, сборки+кинематика, чертежи GD&T, 2.5D CAM, sheet metal, PCB, FEA, MCP-интеграция с AI-агентами | Exact-predicate булевы (наш `draper-topology/boolean.rs`); их LM-солвер скетчей против нашего Newton-Raphson в `draper-sketch`; STEP AP214 роундтрип; MCP-подход к AI-агентам | к просмотру |
| 3 | [SynapsCAD (timschmidt)](https://github.com/timschmidt/synaps-cad) | AI-CAD IDE на Rust+Bevy: парсит и исполняет OpenSCAD-код без вызова бинарника OpenSCAD, точная арифметика на Hyperreal-числах вместо float, CSG, тесселляция, экспорт STL/OBJ/3MF | Exact arithmetic (hyperreals) — кандидат на места, где нам не хватает exact-predicate (subtol-сливеры, классификация вырожденных треугольников); их пайплайн тесселляции exact-регионов | к просмотру |
| 4 | [SolidCraft (tangency-labs)](https://github.com/tangency-labs/solidcraft) | Параметрический CAD на чистом Rust: скетчи+констрейнты, фичи (extrude/revolve/sweep/loft/fillet/chamfer/shell/draft/holes/threads/patterns/mirror/split), сборки с joints, sheet metal, STEP/IGES/3MF/STL/OBJ/glTF/URDF, desktop+браузер+MCP | Полный стек «как у нас»: сравнить feature-timeline, их STEP-экспорт и NURBS-керн | к просмотру |
| 4a | [solidcore (подпапка SolidCraft)](https://github.com/tangency-labs/solidcraft/tree/main/solidcore) | NURBS-геометрическое ядро SolidCraft | Прямой аналог `draper-geometry`: представление NURBS, PCURVE, тримминг — сравнить структуры и API | к просмотру |
| 5 | [usd-brep (NVIDIA Omniverse)](https://github.com/NVIDIA-Omniverse/usd-brep) | C++/Python библиотека NURBS-based BRep: USD-схема `omniSolid` (BrepArray prims) с полной топологией и NURBS/аналитической геометрией; импорт/экспорт USD↔BRep; валидация, healing, тесселляция; конвертеры OCCT; SMLib-керн (булевы, fillet, sweep, offset) | Прямая связь с нашим `step_to_usd.rs`: их схема BRep-in-USD как референс формата; их валидаторы/healing-инструменты против нашего `draper-topology/healing.rs` | к просмотру |
| 6 | [geomsolver (bmander)](https://bmander.github.io/geomsolver/) | Геометрический солвер (35 лет разработки), Rust + WASM/TypeScript-биндинги: сценарии, анимация, мэшинг, рендер, fitting, SVG-экспорт | Подход к геометрическому решению ограничений — для `draper-sketch` (у нас Newton-Raphson) и параметрических графов VP | к просмотру |
| 7 | [cadrs (netrondev)](https://github.com/netrondev/cadrs) | Параметрический feature-based CAD на Rust + Bevy UI, собственный pure-Rust B-rep керн; крейты `cadrs_kernel/sketch/drawing/fea/render/mcp`; скетчи с констрейнтами, Part Studios, сборки, чертежи, STEP/IGES/STL, импорт документов Onshape, MCP, path tracer, PCB | Зеркальная нам модульность (kernel/sketch/drawing/fea) — сравнить их B-rep керн и STEP-роундтрип с нашими `draper-topology`/`draper-step` | к просмотру |
| 8 | [CADCraft (storytold)](https://github.com/storytold/cadcraft) | Clean-room CAD на чистом Rust: 2D-drafting + 3D, DXF R12-2018 и DWG R13-2018, object snaps, слои, размеры, штриховки, блоки, параметрические констрейнты; egui-фронтенд, WASM-сборка, автоматизация MCP/JSON/CLI | DXF/DWG-интероп (у нас DXF пока нет — их модуль dxf как отправная точка); их egui-паттерны близки нашему draper-viewer | к просмотру |

## Связь с текущим планом (s136, из worklog_new.md)

- **usd-brep** → `step_to_usd` / USD-экспорт: схема BrepArray, валидация и healing BRep в USD.
- **vcad, cadrs, SolidCraft, next.BREP.io** → собственные Rust BRep-керны: булевы на точных предикатах, fillet/blend, shell — прямые кандидаты на сравнение с `draper-topology` + `draper-geometry` (актуально для s136-п.2: dual-call contour spread #27977).
- **synaps-cad** → точная арифметика (Hyperreal) — потенциальный инструмент против subtol-сливеров (s136-п.1: миксы detail_level × масштаб модели).
- **geomsolver** → скетч-констрейнты и параметрика (draper-sketch, VP-графы).
- **cadcraft** → DXF/DWG-интероп и egui-паттерны.

## Правила ведения

- При изучении источника обновлять колонку «Статус»: `к просмотру` → `изучен (дата, сессия)` с кратким выводом в worklog.
- Не копировать код слепо: у 3Draper своё ядро без внешних CAD-кернов (OCCT, Parasolid) — заимствовать только идеи и подходы, проверяя лицензии.
