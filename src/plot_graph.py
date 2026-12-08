import altair as alt

def create_chart(df, dark):
    data = df.reset_index()
    series = list(df.columns)

    colors = (
        ["#60A5FA", "#34D399"]
        if dark else ["#0068C9", "#7CC4FA"]
    )

    foreground = "#E2E8F0" if dark else "#31333F"
    background = "#171B24" if dark else "#FFFFFF"
    grid = "#374151" if dark else "#E6EAF1"

    return (
        alt.Chart(data)
        .transform_fold(series, as_=["Series", "Value"])
        .mark_line(strokeWidth=2.5)
        .encode(
            x=alt.X("Time (s):Q", title="Time (s)"),
            y=alt.Y("Value:Q", title=None),
            color=alt.Color(
                "Series:N",
                scale=alt.Scale(domain=series, range=colors),
                legend=alt.Legend(title=None),
            ),
            tooltip=["Time (s):Q", "Series:N", "Value:Q"],
        )
        .properties(
            height=320,
            background=background,
        )
        .configure_view(stroke=None)
        .configure_axis(
            labelColor=foreground,
            titleColor=foreground,
            gridColor=grid,
            domainColor=grid,
            tickColor=grid,
        )
        .configure_legend(
            labelColor=foreground,
            titleColor=foreground,
        )
    )