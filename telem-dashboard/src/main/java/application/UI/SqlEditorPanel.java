package application.UI;

import org.jfree.chart.ChartFactory;
import org.jfree.chart.JFreeChart;
import org.jfree.chart.plot.PlotOrientation;
import org.jfree.chart.ChartPanel;
import org.jfree.data.xy.XYSeries;
import org.jfree.data.xy.XYSeriesCollection;

import javax.swing.*;
import java.awt.*;
import java.sql.Connection;
import java.sql.DriverManager;
import java.sql.SQLException;
import java.sql.ResultSet;
import java.sql.PreparedStatement;
import java.util.concurrent.ExecutionException;
import java.util.List;
import java.util.ArrayList;
import java.util.Map;
import java.util.LinkedHashMap;

import java.sql.ResultSetMetaData;
import javax.swing.table.DefaultTableModel;


public class SqlEditorPanel extends JPanel {
    //Database connection URL  //"jdbc:sqlite:file:telem_dashboard_v2.db?mode=ro"; (for future cases use this database URL)
    private static final String DATABASE_URL = "jdbc:sqlite:file:///mnt/c/Users/henry/OneDrive/Documents/ChatGPT/PROVE/legacy-graph-test/telem_dashboard_graph_test.db?mode=ro"; // current migrated database for test data 
    private static final String DEFAULT_TABLE = "telemetry_readings_seconds";
    private static final int MAX_ROWS = 1000;
    //Run Button
    private final JButton runQueryButton = new JButton("Run Query");
    private final JComboBox<String> queryMode = new JComboBox<>(new String[]{"Guided Query","Custom SQL","Statistics"});
    //Toolbar
    private final JLabel statusLabel = new JLabel();
    //results tabs
    private final JTabbedPane resultsTabs = new JTabbedPane();
    private int queryNumber;
    //Guided query input
    private final GuidedQueryPane guidedPane;
    //Custom SQL queries
    private final JTextArea customSqlQueryArea = new JTextArea(8, 25);
    private final JScrollPane customQueryScrollPane = new JScrollPane(customSqlQueryArea);
    
    //statistics inputs
    private final JComboBox<String> statsChoiceField = new JComboBox<>(new String[]{"Row Count","Average Value","Minimum Value","Maximum Value" });
    private final JTextField statsFromField = new JTextField("telemetry_readings_seconds");
    private final JTextField statsSessionIdField = new JTextField();
    private final JTextField statsNodeIdField = new JTextField();
    private final JTextField statsFrameIndexField = new JTextField();
    private final JTextField statsDataIndexField = new JTextField();
    private final JTextField statsColumnField = new JTextField("value");
    private final JTextField statsWhereField = new JTextField("");
    public SqlEditorPanel()
    {
        super (new BorderLayout(10,10));
        setBorder(
            BorderFactory.createEmptyBorder(10,10,10,10)
        );
        
        //stats text field
        statsWhereField.putClientProperty("JTextField.placeholderText", "OPTIONAL: value > 100");
    
    //Left column section of the SQL editor panel
        JPanel queryColumnPanel = new JPanel(new CardLayout());
        queryColumnPanel.setPreferredSize(new Dimension(390, 550));
        guidedPane = new GuidedQueryPane();

        
        //custom SQL Query section
        JPanel customPanel = new JPanel(new BorderLayout());
        customPanel.setBorder(BorderFactory.createTitledBorder("Custom SQL Query"));
        // maybe add line numbers here


        customSqlQueryArea.setLineWrap(true);
        customSqlQueryArea.setFont(new Font(Font.MONOSPACED, Font.PLAIN, 14));
        customQueryScrollPane.setVerticalScrollBarPolicy(JScrollPane.VERTICAL_SCROLLBAR_AS_NEEDED);
        customQueryScrollPane.setHorizontalScrollBarPolicy(JScrollPane.HORIZONTAL_SCROLLBAR_AS_NEEDED);
        customQueryScrollPane.getVerticalScrollBar().setUnitIncrement(16);
        customQueryScrollPane.getHorizontalScrollBar().setUnitIncrement(16);
        customPanel.add(customQueryScrollPane, BorderLayout.CENTER);

        //stats section
        JPanel statsPanel = new JPanel(new BorderLayout());
        statsPanel.setBorder(BorderFactory.createTitledBorder("Statistics Query"));


        //stats text field
        statsSessionIdField.putClientProperty("JTextField.placeholderText", "Insert session ID here");
        statsNodeIdField.putClientProperty("JTextField.placeholderText", "Insert node ID here");
        statsFrameIndexField.putClientProperty("JTextField.placeholderText", "Insert frame index here");
        statsDataIndexField.putClientProperty("JTextField.placeholderText", "Insert data index here");
        statsWhereField.putClientProperty("JTextField.placeholderText", "OPTIONAL: value > 100");
        
        
        JPanel statsFields = new JPanel(new GridLayout(0,1,0,6));

        JScrollPane statsScrollPane = new JScrollPane(statsFields);
        statsScrollPane.getVerticalScrollBar().setUnitIncrement(16);
        statsScrollPane.getHorizontalScrollBar().setUnitIncrement(16);
        
        statsFields.add(createRow("Statistics", statsChoiceField));
        statsFields.add(createRow("Table", statsFromField));
        statsFields.add(createRow("session_id", statsSessionIdField));
        statsFields.add(createRow("node_id", statsNodeIdField));
        statsFields.add(createRow("frame_index", statsFrameIndexField));
        statsFields.add(createRow("data_index", statsDataIndexField));
        statsFields.add(createRow("Column", statsColumnField));
        statsFields.add(createRow("Filter", statsWhereField));
        statsPanel.add(statsScrollPane, BorderLayout.CENTER);
    
        
        queryColumnPanel.add(guidedPane, "Guided Query");
        queryColumnPanel.add(customPanel, "Custom SQL");
        queryColumnPanel.add(statsPanel, "Statistics");
        queryMode.addActionListener(e ->((CardLayout) queryColumnPanel.getLayout()).show(queryColumnPanel,(String) queryMode.getSelectedItem())
);
        add(queryColumnPanel, BorderLayout.WEST);
        // Run Query Button
        
        runQueryButton.setBackground(new Color(46,125,50));
        runQueryButton.setForeground(Color.BLACK);
        JPanel toolbar = new JPanel(new FlowLayout(FlowLayout.LEFT, 8, 4));
        toolbar.add(queryMode);
        toolbar.add(runQueryButton);
        toolbar.add(statusLabel);
        // for future toolbar buttons

        // graphing results tabs
        resultsTabs.setTabLayoutPolicy(JTabbedPane.SCROLL_TAB_LAYOUT);
        JPanel resultsPanel = new JPanel(new BorderLayout(0,8));
        resultsPanel.add(resultsTabs, BorderLayout.CENTER);
        resultsPanel.add(toolbar, BorderLayout.NORTH);
        add(resultsPanel, BorderLayout.CENTER);
        runQueryButton.addActionListener(e -> runQuery());
        guidedPane.refresh();
    }
    // Builds SQL using selected query mode
    private QueryRequest buildQuery()
    {
        String mode = (String) queryMode.getSelectedItem();
        if("Custom SQL".equals(mode))
        {
            String sql = customSqlQueryArea.getText().trim();
            if (sql.isEmpty())
            {
                throw new IllegalArgumentException( "Please enter a query in Custom SQL.");
            }
            return new QueryRequest(mode,sql,List.of(),false);
        }
            List<String> filters = new ArrayList<>();
            List<Object> parameters = new ArrayList<>();
            addFilter(filters,parameters,"session_id", statsSessionIdField,false);
            addFilter(filters,parameters, "node_id", statsNodeIdField,true);
            addFilter(filters,parameters,"frame_index",statsFrameIndexField,true);
            addFilter(filters,parameters, "data_index", statsDataIndexField,true);
            if (!statsWhereField.getText().isBlank())
            {
                filters.add("(" + statsWhereField.getText().trim() + ")");
            }
            String column = statsChoiceField.getSelectedIndex() ==0?"":identifier(textOrDefault(statsColumnField, "value"));
            String selection = switch(statsChoiceField.getSelectedIndex())
            {
                case 1 -> "AVG(" + column + ") AS average_value";
                case 2 -> "MIN(" + column + ") AS minimum_value";
                case 3 -> "MAX(" + column + ") AS maximum_value";
                default -> "COUNT(*) AS reading_count";
            };
            String table = identifier(textOrDefault(statsFromField,DEFAULT_TABLE));
            String sql = "SELECT " + selection + " FROM " + table;
            if (!filters.isEmpty())
            {
                sql += " WHERE " + String.join(" AND ", filters);
            }
            return new QueryRequest(mode,sql,List.copyOf(parameters),false);
    }
    
    private void runQuery()
    {
        if (!runQueryButton.isEnabled())
        {
            return;
        }
        final List<QueryRequest> requests;
        try
        {
            requests = "Guided Query".equals(queryMode.getSelectedItem())? guidedPane.buildRequests():List.of(buildQuery());
        }
        catch (IllegalArgumentException error)
        {
            JOptionPane.showMessageDialog(this, error.getMessage(), "Check Query Inputs", JOptionPane.ERROR_MESSAGE);
            return;
        }
        final QueryRequest request = requests.get(0);
        runQueryButton.setEnabled(false);
        queryMode.setEnabled(false);
        statusLabel.setText("Running " + request.mode() + "...");
        new SwingWorker<QueryResult, Void>()
        {
            @Override
            protected QueryResult doInBackground() throws SQLException
            {
                return executeQueries(requests);
            }
            @Override 
            protected void done()
            {
                try
                {
                    showResult(request,get());
                }
                catch(InterruptedException Error)
                {
                    Thread.currentThread().interrupt();
                    statusLabel.setText("Query interrupted");
                }
                catch (ExecutionException error)
                {
                    statusLabel.setText("Query failed: " + error.getCause().getMessage());
                    JOptionPane.showMessageDialog(SqlEditorPanel.this, error.getCause().getMessage(), "Database Query Failed", JOptionPane.ERROR_MESSAGE);
                }
                finally
                {
                    runQueryButton.setEnabled(true);
                    queryMode.setEnabled(true);
                }
            }
        }.execute();
        
    }
    private QueryResult executeQueries(List<QueryRequest> requests) throws SQLException
    {
        // query execution logic
        List<String> columns = new ArrayList<>();
        List<Object[]> rows = new ArrayList<>();
        boolean truncated = false;
        try(Connection connection = DriverManager.getConnection(DATABASE_URL))
        {
            connection.setAutoCommit(false);
            for (QueryRequest request : requests)
            {
                try(PreparedStatement statement = connection.prepareStatement(request.sql()))
                {
                    for(int i = 0; i < request.parameters().size();i++)
                    {
                        statement.setObject(i+1,request.parameters().get(i));
                    }
                    statement.setMaxRows(MAX_ROWS + 1);
                try (ResultSet results = statement.executeQuery())
                {
                    ResultSetMetaData metadata = results.getMetaData();
                    int columnCount = metadata.getColumnCount();
                    if (columns.isEmpty())
                    {
                        for (int i =1; i<=columnCount; i ++)
                        {
                            columns.add(metadata.getColumnLabel(i));
                        }
                    }
                    int queryRows = 0;
                    while (results.next())
                    {
                        if (queryRows == MAX_ROWS)
                        {
                            truncated = true;
                            break;
                        }
                        Object[] row = new Object[columnCount];
                        for (int i = 0; i < columnCount; i++)
                        {
                            row[i] = results.getObject(i+1);
                        }
                        rows.add(row);
                        queryRows++;
                        }
                    }
                }
            }
            connection.commit();
        }
        JFreeChart chart = createChart(requests.get(0),columns,rows);
        return new QueryResult(columns, rows, truncated, chart);
    }
    private JFreeChart createChart(QueryRequest request, List<String> columns, List<Object[]> rows)
    {
        if ("Statistics".equals(request.mode())|| rows.isEmpty())
        {
            return null;
        }
        int x = columnIndex(columns,"time_seconds");
        String xLabel = "Time (seconds)";
        if (x < 0)
        {
            x = columnIndex(columns, "time_ms");
            xLabel = "Time (milliseconds)";
        }
        int y = columnIndex(columns, "value");
        if (x < 0 || y <0)
        {
            return null;
        }
        int queryLabel = columnIndex(columns, "query_label");
        int session = columnIndex(columns, "session_id");
        int node = columnIndex(columns, "node_id");
        int frame = columnIndex(columns, "frame_index");
        int data = columnIndex(columns, "data_index");
        boolean identified = session >= 0 && node >= 0 && frame >= 0 && data >= 0;
        Map<String, XYSeries> seriesBySensor = new LinkedHashMap<>();
        for (Object[] row : rows)
        {
            if (!(row[x] instanceof Number time) || !(row[y] instanceof Number value))
            {
                continue;
            }
            double timeValue = time.doubleValue();
            double sensorValue = value.doubleValue();
            if (!Double.isFinite(timeValue) || !Double.isFinite(sensorValue))
            {
                continue;
            }
            String key = queryLabel >= 0
                ? String.valueOf(row[queryLabel]): identified ? row[session] + "/" + row[node] + "/" + row[frame] + "/" + row[data]
                : "Query Result";
            XYSeries series = seriesBySensor.computeIfAbsent(key, name -> new XYSeries(name, true, true));
            series.add(timeValue, sensorValue);
            
        }
        if (seriesBySensor.isEmpty())
        {
            return null;
        }
        XYSeriesCollection dataset = new XYSeriesCollection();
        seriesBySensor.values().forEach(dataset::addSeries);
        if (queryLabel >= 0 || identified || request.singleSensor())
        {
            return ChartFactory.createXYLineChart("Query Result", xLabel, "Value", dataset, PlotOrientation.VERTICAL, true, true, false);
        }
        return ChartFactory.createScatterPlot("Query Result", xLabel, "Value", dataset, PlotOrientation.VERTICAL, true, true, false);

    }
    
    private void showResult(QueryRequest request, QueryResult result)
    {
        JComponent content;
        if (result.chart() != null)
        {
            content = new ChartPanel(result.chart());
        }
        else
        {
            DefaultTableModel model = new DefaultTableModel(result.rows().toArray(new Object[0][]), result.columns().toArray())
            {
                @Override 
                public boolean isCellEditable(int row, int column)
                {
                    return false;
                }
            };
            content = new JScrollPane(new JTable(model));

        }
        String message = result.rows().size() + " rows returned.";
        if (result.truncated())
        {
            message += " At least one query was limited to " + MAX_ROWS + " rows.";
        }
        JPanel page = new JPanel(new BorderLayout());
        page.add(content, BorderLayout.CENTER);
        String title = request.mode() + " " + (++queryNumber);
        resultsTabs.addTab(title, page);
        int tabIndex = resultsTabs.indexOfComponent(page);
        resultsTabs.setTabComponentAt(tabIndex, createTabHeader(title, page));
        resultsTabs.setToolTipTextAt(tabIndex, message);
        resultsTabs.setSelectedComponent(page);
        statusLabel.setText(message);
    }

    private static void addFilter(List<String> filters, List<Object> parameters, String column, JTextField field, boolean numeric)
    {
        String text = field.getText().trim();
        if (text.isEmpty())
        {
            return;
        }
        Object value = text;
        if (numeric)
        {
            try
            {
                int number = Integer.parseInt(text);
                if (number < 0)
                {
                    throw new NumberFormatException();
                }
                value = number;

            }
            catch (NumberFormatException e)
            {
                throw new IllegalArgumentException(column + " must be a non-negative integer.");
            }
            
        }
        filters.add(column + " = ?");
        parameters.add(value);
    }
    private static String identifier(String name)
    {
        if (!name.matches("[A-Za-z_][A-Za-z0-9_]*"))
        {
            throw new IllegalArgumentException("Invalid identifier: " + name);
        }
        return "[" + name + "]";
    }
    private static String textOrDefault(JTextField field, String fallback)
    {
        String text = field.getText().trim();
        return text.isEmpty() ? fallback : text;

    }
    private static int columnIndex(List<String> columns, String name)
    {
        for (int i = 0; i < columns.size(); i++)
        {
            if (columns.get(i).equalsIgnoreCase(name))
            {
                return i;
            }
        }
        return -1;
    }
    private JPanel createTabHeader(String title, JPanel page)
    {
        JPanel header = new JPanel(new FlowLayout(FlowLayout.LEFT,5,0));
        header.setOpaque(false);
        JLabel titleLabel = new JLabel(title);
        JButton closeButton = new JButton("×");
        closeButton.setFocusable(false);
        closeButton.setMargin(new Insets(0, 4, 0, 4));
        closeButton.addActionListener(e -> resultsTabs.remove(page));
        header.add(titleLabel);
        header.add(closeButton);
        return header;
    }


    // Creates a row with a label and an input component
    private JPanel createRow(String labelText, JComponent input)
        {
        JPanel row = new JPanel(new BorderLayout(8,0));
        JLabel label = new JLabel(labelText);
        label.setPreferredSize(new Dimension(90,24));   
        row.add(label, BorderLayout.WEST);
        row.add(input, BorderLayout.CENTER);
        return row;
    }
    private final class GuidedQueryPane extends JPanel
    {
        private final JPanel rowsPanel = new JPanel();
        private final List<QueryRow> rows = new ArrayList<>();
        private final JButton addButton = new JButton("+");
        private final JButton refreshButton = new JButton("Refresh");
        //maybe add a delete query button here
        private final JLabel sessionLabel = new JLabel("Loading latest session...");
        private Catalog catalog;
        private boolean loading;
        GuidedQueryPane()
        {
            super(new BorderLayout(0,8));
            setBorder(BorderFactory.createTitledBorder("Guided Queries"));
            rowsPanel.setLayout(new BoxLayout(rowsPanel, BoxLayout.Y_AXIS));
            JScrollPane scroll = new JScrollPane(rowsPanel);
            scroll.getVerticalScrollBar().setUnitIncrement(16);
            JPanel buttons = new JPanel(new FlowLayout(FlowLayout.LEFT));
            buttons.add(addButton);
            buttons.add(refreshButton);
            add(sessionLabel,BorderLayout.NORTH);
            add(scroll, BorderLayout.CENTER);
            add(buttons, BorderLayout.SOUTH);
            addButton.addActionListener(e->addRow());
            refreshButton.addActionListener(e->refresh());
            refreshButton.setToolTipText("Reload latest session and reset selections");
            addButton.setEnabled(false);
            addRow();
        }
        private void addRow()
        {
            QueryRow row = new QueryRow();
            rows.add(row);
            rowsPanel.add(row);
            updateRows();
        }
        private void updateRows()
        {
            for(int i = 0; i<rows.size();i++)
            {
                rows.get(i).setBorder(BorderFactory.createTitledBorder("Query " + (i+1)));
            }
            rowsPanel.revalidate();
            rowsPanel.repaint();
        }
        void refresh()
        {
            if(loading) return;
            loading = true;
            addButton.setEnabled(false);
            refreshButton.setEnabled(false);
            sessionLabel.setText("loading latest session...");
            new SwingWorker<Catalog, Void>()
            {
                @Override
                protected Catalog doInBackground() throws SQLException
                {
                    return readCatalog();
                }
                @Override
                protected void done()
                {
                    catalog = null;
                    sessionLabel.setToolTipText(null);
                    try
                    {
                        catalog = get();
                        sessionLabel.setText(catalog == null ? "No sessions found" : "Latest session:" + java.time.format.DateTimeFormatter.ofPattern("yyyy-MM-dd HH:mm:ss z").withZone(java.time.ZoneId.systemDefault()).format(java.time.Instant.ofEpochMilli(catalog.startedAt())));
                    }
                    catch (InterruptedException e)
                    {
                        Thread.currentThread().interrupt();
                        sessionLabel.setText("Loading interrupted");
                    }
                    catch (ExecutionException e)
                    {
                        sessionLabel.setText("Failed to load catalog, check database connection and try again");
                        sessionLabel.setToolTipText(e.getCause().getMessage());
                    }
                    finally
                    {
                        loading = false;
                        refreshButton.setEnabled(true);
                        addButton.setEnabled(catalog != null && !catalog.signals().isEmpty());
                        rows.clear();
                        rowsPanel.removeAll();
                        addRow();
                }
            }
         }
        .execute();
         }
        private Catalog readCatalog() throws SQLException
        {
            try(Connection db = DriverManager.getConnection(DATABASE_URL))
            {
                db.setAutoCommit(false);
                String sessionID;
                long startedAt;
                try (var statement = db.prepareStatement(
                    """
                    SELECT f.session_id,
                    MIN(r.parsed_at_ms)
                    AS started_at
                    FROM telemetry_readings r
                    JOIN dataPoints_FIELDS d
                    ON d.data_point_id = r.data_point_id
                    JOIN CAN_FRAME_FIELDS f
                    ON f.frame_config_id = d.frame_config_id
                    GROUP BY f.session_id
                    ORDER BY started_at DESC, f.session_id DESC
                    LIMIT 1
                """);
                var result = statement.executeQuery())
                {
                    if (!result.next())
                    {
                        return null;
                    }
                    sessionID = result.getString("session_id");
                    startedAt = result.getLong("started_at");
                }
                List<SignalChoice> signals = new ArrayList<>();
                try (var statement = db.prepareStatement("""
                    SELECT
                    d.data_point_id,
                    f.node_id,
                    f.nodeName,
                    f.frame_index,
                    d.data_index,
                    d.dataName
                    FROM dataPoints_Fields d
                    JOIN CAN_Frame_Fields f
                    ON f.frame_config_id = d.frame_config_id
                    WHERE f.session_id = ?
                    AND EXISTS(
                        SELECT 1
                        FROM telemetry_readings r
                        WHERE r.data_point_id = d.data_point_id
                        )
                        ORDER BY
                        f.node_id, f.frame_index, d.data_index
                """))
                {
                    statement.setString(1, sessionID);
                    try (var result = statement.executeQuery())
                    {
                        while (result.next())
                        {
                            signals.add(new SignalChoice(
                                result.getLong("data_point_id"),
                                result.getInt("node_id"),
                                result.getString("nodeName"),
                                result.getInt("frame_index"),
                                result.getInt("data_index"),
                                result.getString("dataName")
                            ));
                        }
                    }
                }
                db.commit();
                return new Catalog(sessionID, startedAt, List.copyOf(signals));

            }
        }
        List<QueryRequest> buildRequests()
        {
            if(loading)
            {
                throw new IllegalArgumentException("Wait for node list to finish loading.");
            }
            if(catalog == null)
            {
                throw new IllegalArgumentException("No sessions found in the database.");
            }
            List<QueryRequest> requests = new ArrayList<>();
            for(int i=0; i<rows.size();i++)
            {
                SignalChoice signal = (SignalChoice) rows.get(i).dataBox.getSelectedItem();
                if(signal == null)
                {
                    throw new IllegalArgumentException("Query " + (i+1) + ": select a node,frame, and data point.");
                }
                String label = "Query" + (i+1) + ": " + signal.nodeId() + " " + signal.nodeName() + " / frame " + signal.frameIndex() + " / " + signal;
                requests.add(new QueryRequest("Guided Query", """ 
                SELECT
                ? AS query_label,
                f.session_id,
                f.node_id,
                f.nodeName,
                f.frame_index,
                d.data_index,
                d.dataName,
                r.elapsed_ns/1000000000.0 AS time_seconds,
                r.value
                FROM telemetry_readings r
                JOIN dataPoints_Fields d
                ON d.data_point_id = r.data_point_id
                JOIN CAN_Frame_Fields f
                ON f.frame_config_id = d.frame_config_id
                WHERE r.data_point_id = ?
                ORDER BY r.elapsed_ns, r.group_sequence,r.reading_id
                """, 
                List.of(label, signal.id()),
                true));
            }
            return List.copyOf(requests);
        }
    private final class QueryRow extends JPanel
    {
        private final JComboBox<NodeChoice> nodeBox = new JComboBox<>();
        private final JComboBox<Integer> frameBox = new JComboBox<>();
        private final JComboBox<SignalChoice> dataBox = new JComboBox<>();
        private final JPanel details = new JPanel(new GridLayout(0,1,0,6));
        private boolean changingNode;
        QueryRow()
            {
                super(new BorderLayout(0,6));
                nodeBox.setRenderer(promptRenderer("Select Node..."));
                frameBox.setRenderer(promptRenderer("Select Frame..."));
                dataBox.setRenderer(promptRenderer("Select Data Point..."));
                if (catalog != null)
                {
                    catalog.signals().stream().map(s -> new NodeChoice(s.nodeId(), s.nodeName())).distinct().forEach(nodeBox::addItem);
                }
                nodeBox.setSelectedIndex(-1);
                nodeBox.setEnabled(nodeBox.getItemCount() > 0);
                dataBox.setEnabled(false);
                add(createRow("Node ID", nodeBox), BorderLayout.NORTH);
                details.add(createRow("Frame Index", frameBox));
                details.add(createRow("Data Index", dataBox));
                details.setVisible(false);
                add(details, BorderLayout.CENTER);
                JButton remove = new JButton("Remove Query");
                remove.addActionListener(e -> {
                    rows.remove(this);
                    rowsPanel.remove(this);
                    if (rows.isEmpty())
                    {
                        addRow();
                    }
                    else
                    {
                        updateRows();
                    }
            });
            add(remove, BorderLayout.SOUTH);
            nodeBox.addActionListener(e -> nodeChanged());
            frameBox.addActionListener(e -> frameChanged());
        }
        private void nodeChanged()
        {
            changingNode = true;
            frameBox.removeAllItems();
            dataBox.removeAllItems();
            dataBox.setEnabled(false);
            NodeChoice node = (NodeChoice) nodeBox.getSelectedItem();
            if (node != null)
            {
                catalog.signals().stream().filter(s->s.nodeId()==node.id()).map(SignalChoice::frameIndex).distinct().forEach(frameBox::addItem);
            }
            frameBox.setSelectedIndex(-1);
            details.setVisible(node != null);
            changingNode = false;
            updateRows();
        }
        private void frameChanged()
        {
            if (changingNode)
            {
                return;
            }
            dataBox.removeAllItems();
            NodeChoice node = (NodeChoice) nodeBox.getSelectedItem();
            Integer frame = (Integer) frameBox.getSelectedItem();
            if(node != null && frame != null)
            {
                catalog.signals().stream().filter(s->s.nodeId()==node.id() && s.frameIndex()==frame).forEach(dataBox::addItem);
            }
            dataBox.setSelectedIndex(-1);
            dataBox.setEnabled(dataBox.getItemCount() > 0);
        }
        @Override
        public Dimension getMaximumSize()
            {
                return new Dimension(Integer.MAX_VALUE,getPreferredSize().height);
            }
        }
    }
    private static ListCellRenderer<Object> promptRenderer(String prompt)
    {
        DefaultListCellRenderer renderer = new DefaultListCellRenderer();
        return(list,value,index,selected,focus)-> renderer.getListCellRendererComponent(list,value == null ? prompt : value, index, selected, focus);
    }
    private record NodeChoice(int id, String name)
        {
            @Override
            public String toString()
            {
                return id + " - " + name;
            }
        }
    private record SignalChoice(long id, int nodeId, String nodeName, int frameIndex, int dataIndex, String dataName)
        {
            @Override
            public String toString()
            {
                return "data " + dataIndex + " - " + dataName;
            }
        }
        private record Catalog(String sessionId, long startedAt, List<SignalChoice> signals)
        {}


    private record QueryRequest(String mode, String sql, List<Object> parameters, boolean singleSensor)
    {

    }
    private record QueryResult(List<String> columns, List<Object[]> rows, boolean truncated, JFreeChart chart)
    {

    }
    

}
