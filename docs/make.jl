using Documenter
using DocumenterVitepress
using Parking

DocMeta.setdocmeta!(
    Parking,
    :DocTestSetup,
    :(using Parking);
    recursive = true,
)

# The documentation is bilingual. English lives at the repository root under
# `docs/src/`; the Chinese translation lives under `docs/src/zh/`. A single
# `makedocs` call builds both page trees, exposed as the "English" and "中文"
# top-level sections of the sidebar.
#
# To add or update a page, edit the matching file in BOTH `docs/src/` (English)
# and `docs/src/zh/` (Chinese) so the two languages stay in sync.
makedocs(;
    sitename = "Parking.jl",
    authors = "Parking contributors",
    format = DocumenterVitepress.MarkdownVitepress(;
        repo = "https://github.com/henry2004y/Parking.jl",
        devbranch = "main",
        devurl = "dev",
    ),
    modules = [Parking],
    pages = [
        "English" => [
            "Home" => "index.md",
            "Scene planner" => "scene_planner.md",
            "Garage Analysis" => "garage_analysis.md",
            "Walkthrough" => "walkthrough.md",
            "Examples" => [
                joinpath("examples", "index.md"),
                joinpath("examples", "three_rows_parking.md"),
                joinpath("examples", "perpendicular_parking.md"),
                joinpath("examples", "perpendicular_nose_out.md"),
                joinpath("examples", "parallel_parking.md"),
            ],
            "API Reference" => "api.md",
        ],
        "中文" => [
            "首页" => joinpath("zh", "index.md"),
            "场景规划" => joinpath("zh", "scene_planner.md"),
            "车库分析" => joinpath("zh", "garage_analysis.md"),
            "完整流程" => joinpath("zh", "walkthrough.md"),
            "示例" => [
                joinpath("zh", "examples", "index.md"),
                joinpath("zh", "examples", "three_rows_parking.md"),
                joinpath("zh", "examples", "perpendicular_parking.md"),
                joinpath("zh", "examples", "perpendicular_nose_out.md"),
                joinpath("zh", "examples", "parallel_parking.md"),
            ],
            "API 参考" => joinpath("zh", "api.md"),
        ],
    ],
    checkdocs = :warn,
    clean = true,
)

DocumenterVitepress.deploydocs(;
    repo = "github.com/henry2004y/Parking.jl",
    target = "build",
    branch = "gh-pages",
    devbranch = "main",
    push_preview = true,
)
