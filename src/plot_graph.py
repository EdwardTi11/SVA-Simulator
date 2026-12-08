import altair as alt

def create_chart(df):
    data = df.reset_index()
    series = list(df.columns)

    return (
        alt.Chart(data)
        .transform_fold(series, as_=["Series", "Value"])
        .mark_line(strokeWidth=2.5)
        .encode(
            x=alt.X("Time (s):Q", title="Time (s)"),
            y=alt.Y("Value:Q", title=None),
            color=alt.Color(
                "Series:N",
                scale=alt.Scale(
                    range=["#60A5FA", "#34D399"]
                ),
                legend=alt.Legend(title=None),
            ),
            tooltip=["Time (s):Q", "Series:N", "Value:Q"],
        )
        .properties(height=320)
        .configure_view(stroke=None)
    )